/*
 * tiny4412_1wire_host.c
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * LCD-CPU one wire communication for Mini6410 from
 *         FriendlyARM Guangzhou CO., LTD.
 *
 * Copyright (c) 2010 FriendlyARM Guangzhou CO., LTD.  <http://www.arm9.net>
 *
 * ChangeLog
 *
 *
 * 2010-10-14: Russell Guo <russell.grey@gmail.com>
 *      - Initial version
 *      -- request touch-screen data
 *      -- request LCD type, Firmware version
 *      -  Backlight control
 *
 * the CRC-8 functions is based on web page from http://lfh1986.blogspot.com
 *
 * Ported to Linux 5.15
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/input.h>
#include <linux/miscdevice.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/timer.h>
#include <linux/poll.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/io.h>
#include <linux/clk.h>
#include <linux/gpio.h>
#include <linux/pwm.h>
#include <linux/i2c.h>
#include <linux/reboot.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/seq_file.h>
#include <linux/version.h>

#undef DEBUG
#define DEBUG
#ifdef DEBUG
#define DPRINTK(x...) {printk("%s(%d): ",__FUNCTION__ ,__LINE__);printk(x);}
#else
#define DPRINTK(x...) (void)(0)
#endif

// 使用设备树获取 GPIO，不再使用硬编码
static int gpio_1wire = -1;

#define TOUCH_DEVICE_NAME	"touchscreen-1wire"
#define BACKLIGHT_DEVICE_NAME	"backlight-1wire"
#define SAMPLE_BPS 9600

#define SLOW_LOOP_FEQ 25
#define FAST_LOOP_FEQ 60

#define REQ_KEY  0x30U
#define REQ_TS   0x40U
#define REQ_INFO 0x60U

// 全局变量声明
static struct platform_device *global_pdev;
static volatile unsigned int io_bit_count;
static volatile unsigned int io_data;
static volatile unsigned char one_wire_request;

// 单线通信状态机状态
enum {
	IDLE,
	START,
	REQUEST,
	WAITING,
	RESPONSE,
	STOPING,
} one_wire_status = IDLE;

// Touch Screen driver interface
//
static DECLARE_WAIT_QUEUE_HEAD(ts_waitq);
static int ts_ready;
static int has_ts_data = 1;
static int has_key_data = 0;
static unsigned ts_status;
static int resumed = 0;

static struct input_dev *ts_if = NULL;
static int key_codes[] = { 172, KEY_MENU, KEY_BACK };
static int last_key = 0;

static void ts_if_report_key(int key) {
	int changed = last_key ^ key;
	int down = (key > last_key);
	int i;

	if (!changed || !ts_if)
		return;

	last_key = key;

	for (i = 0; i < ARRAY_SIZE(key_codes); i++) {
		if (changed & (1 << i)) {
			input_report_key(ts_if, key_codes[i], down);
		}
	}

	input_sync(ts_if);
	return;
}

void register_ts_if_dev(struct input_dev *dev) {
	int i;

	set_bit(EV_KEY, dev->evbit);

	for (i = 0; i < ARRAY_SIZE(key_codes); i++) {
		input_set_capability(dev, EV_KEY, key_codes[i]);
	}

	ts_if = dev;
}

static inline void notify_ts_data(unsigned x, unsigned y, unsigned down)
{
	if (!down && !(ts_status &(1U << 31))) {
		// up repeat, give it up
		return;
	}

	ts_status = ((x << 16) | (y)) | (down << 31);
	ts_ready = 1;
	wake_up_interruptible(&ts_waitq);
}

static ssize_t ts_read(struct file *filp, char *buffer, size_t count, loff_t *ppos)
{
	unsigned long err;

	if (!ts_ready) {
		if (filp->f_flags & O_NONBLOCK)
			return -EAGAIN;
		else
			wait_event_interruptible(ts_waitq, ts_ready);
	}

	ts_ready = 0;

	if (count < sizeof ts_status) {
		return -EINVAL;
	} else {
		count = sizeof ts_status;
	}

	err = copy_to_user((void *)buffer, (const void *)(&ts_status), sizeof ts_status);
	return err ? -EFAULT : sizeof ts_status;
}

static unsigned int ts_poll( struct file *file, struct poll_table_struct *wait)
{
	unsigned int mask = 0;

	poll_wait(file, &ts_waitq, wait);

	if (ts_ready)
		mask |= POLLIN | POLLRDNORM;

	return mask;
}

static const struct file_operations ts_fops = {
	.owner		= THIS_MODULE,
	.read		= ts_read,	
	.poll   	= ts_poll,
};

static struct miscdevice ts_misc = {
	.minor		= 181,
	.name		= TOUCH_DEVICE_NAME,
	.fops		= &ts_fops,
};

static DECLARE_WAIT_QUEUE_HEAD(bl_waitq);
static int bl_ready;
static unsigned char backlight_req = 0;
static unsigned char backlight_init_success;

static inline void notify_bl_data(unsigned char a, unsigned char b, unsigned char c)
{
	bl_ready = 1;
	backlight_init_success = 1;
	wake_up_interruptible(&bl_waitq);
}

static ssize_t bl_write(struct file *file, const char *buffer, size_t count, loff_t * ppos)
{
	int ret;
	char buf[4] = {0, 0, 0, 0};
	unsigned v;
	unsigned len;

	if (count == 0) {
		return -EINVAL;
	}

	if (count > sizeof buf - 1) {
		len = sizeof buf - 1;
	} else {
		len = count;
	}

	ret = copy_from_user(buf, buffer, len);
	if (ret) {
		return -EFAULT;
	}

	if (sscanf(buf, "%u", &v) != 1) {
		return -EINVAL;
	}

	if (v > 127) {
		v = 127;
	}

	bl_ready = 0;
	backlight_req = v + 0x80U;

	ret = wait_event_interruptible_timeout(bl_waitq, bl_ready, HZ / 10);
	if (ret < 0) {
		return ret;
	}
	if (ret == 0) {
		return -ETIMEDOUT;
	}

	return count;
}

static const struct file_operations bl_fops = {
	.owner		= THIS_MODULE,
	.write		= bl_write,
};

static struct miscdevice bl_misc = {
	.minor		= MISC_DYNAMIC_MINOR,
	.name		= BACKLIGHT_DEVICE_NAME,
	.fops		= &bl_fops,
};

// for query base info
//
static unsigned lcd_type, firmware_ver;

static inline void notify_info_data(unsigned char _lcd_type,
		unsigned char ver_year, unsigned char week)
{
	if (_lcd_type != 0xFF) {
		lcd_type = _lcd_type;
		firmware_ver = ver_year * 100 + week;

		/* Currently only S702 has hard key */
		if (lcd_type == 24) {
			has_key_data = 1;
		}
	}
}

// Pin access
//
static struct pinctrl *pctrl;
static struct pinctrl_state *pstate_in;
static struct pinctrl_state *pstate_out;

static inline void set_pin_up(void)
{
	/* 在设备树中通过pinctrl配置 */
}

static inline void set_pin_as_input(void)
{
	gpio_direction_input(gpio_1wire);
	//pinctrl_select_state(pctrl, pstate_in);
}

static inline void set_pin_as_output(void)
{
	//pinctrl_select_state(pctrl, pstate_out);
	gpio_direction_output(gpio_1wire, 1);
}

static inline void set_pin_value(int v)
{
	gpio_set_value(gpio_1wire, v);
}

static inline int get_pin_value(void)
{
	return gpio_get_value(gpio_1wire);
}

// CRC
//
static const unsigned char crc8_tab[] = {
0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15,
0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
0x70, 0x77, 0x7E, 0x79, 0x6C, 0x6B, 0x62, 0x65,
0x48, 0x4F, 0x46, 0x41, 0x54, 0x53, 0x5A, 0x5D,
0xE0, 0xE7, 0xEE, 0xE9, 0xFC, 0xFB, 0xF2, 0xF5,
0xD8, 0xDF, 0xD6, 0xD1, 0xC4, 0xC3, 0xCA, 0xCD,
0x90, 0x97, 0x9E, 0x99, 0x8C, 0x8B, 0x82, 0x85,
0xA8, 0xAF, 0xA6, 0xA1, 0xB4, 0xB3, 0xBA, 0xBD,
0xC7, 0xC0, 0xC9, 0xCE, 0xDB, 0xDC, 0xD5, 0xD2,
0xFF, 0xF8, 0xF1, 0xF6, 0xE3, 0xE4, 0xED, 0xEA,
0xB7, 0xB0, 0xB9, 0xBE, 0xAB, 0xAC, 0xA5, 0xA2,
0x8F, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9D, 0x9A,
0x27, 0x20, 0x29, 0x2E, 0x3B, 0x3C, 0x35, 0x32,
0x1F, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0D, 0x0A,
0x57, 0x50, 0x59, 0x5E, 0x4B, 0x4C, 0x45, 0x42,
0x6F, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7D, 0x7A,
0x89, 0x8E, 0x87, 0x80, 0x95, 0x92, 0x9B, 0x9C,
0xB1, 0xB6, 0xBF, 0xB8, 0xAD, 0xAA, 0xA3, 0xA4,
0xF9, 0xFE, 0xF7, 0xF0, 0xE5, 0xE2, 0xEB, 0xEC,
0xC1, 0xC6, 0xCF, 0xC8, 0xDD, 0xDA, 0xD3, 0xD4,
0x69, 0x6E, 0x67, 0x60, 0x75, 0x72, 0x7B, 0x7C,
0x51, 0x56, 0x5F, 0x58, 0x4D, 0x4A, 0x43, 0x44,
0x19, 0x1E, 0x17, 0x10, 0x05, 0x02, 0x0B, 0x0C,
0x21, 0x26, 0x2F, 0x28, 0x3D, 0x3A, 0x33, 0x34,
0x4E, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5C, 0x5B,
0x76, 0x71, 0x78, 0x7F, 0x6A, 0x6D, 0x64, 0x63,
0x3E, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2C, 0x2B,
0x06, 0x01, 0x08, 0x0F, 0x1A, 0x1D, 0x14, 0x13,
0xAE, 0xA9, 0xA0, 0xA7, 0xB2, 0xB5, 0xBC, 0xBB,
0x96, 0x91, 0x98, 0x9F, 0x8A, 0x8D, 0x84, 0x83,
0xDE, 0xD9, 0xD0, 0xD7, 0xC2, 0xC5, 0xCC, 0xCB,
0xE6, 0xE1, 0xE8, 0xEF, 0xFA, 0xFD, 0xF4, 0xF3,
};

#define crc8_init(crc) ((crc) = 0XACU)
#define crc8(crc, v) ( (crc) = crc8_tab[(crc) ^(v)])

// once a session complete
static unsigned total_received, total_error;
static unsigned last_req, last_res;

static void one_wire_session_complete(unsigned char req, unsigned int res)
{
	unsigned char crc;
	const unsigned char *p = (const unsigned char*)&res;
	total_received ++;

	last_res = res;

	crc8_init(crc);
	crc8(crc, p[3]);
	crc8(crc, p[2]);
	crc8(crc, p[1]);

	if (crc != p[0]) {
		// CRC dismatch
		if (total_received > 100) {
			total_error++;
		}
		return;
	}

	switch (req) {
		case REQ_KEY:
			ts_if_report_key(p[1]);
			break;

		case REQ_TS:
			{
				unsigned short x,y;
				unsigned pressed;
				x =  ((p[3] >>   4U) << 8U) + p[2];
				y =  ((p[3] &  0xFU) << 8U) + p[1];
				pressed = (x != 0xFFFU) && (y != 0xFFFU); 
				notify_ts_data(x, y, pressed);
			}
			break;

		case REQ_INFO:
			notify_info_data(p[3], p[2], p[1]);
			break;

		default:
			notify_bl_data(p[3], p[2], p[1]);
			break;
	}
}

// one-wire protocol core
static unsigned long TCNT_FOR_SAMPLE_BIT;
static unsigned long TCNT_FOR_FAST_LOOP;
static unsigned long TCNT_FOR_SLOW_LOOP;

// 定时器寄存器定义
#define EXYNOS4_PA_TIMER		0x139D0000
#define S3C2410_TCFG0			0x00
#define S3C2410_TCFG1			0x04
#define S3C2410_TCON			0x08
#define S3C2410_TCNTB(n)		(0x0C + ((n) * 0x0C))
#define S3C2410_TCMPB(n)		(0x10 + ((n) * 0x0C))
#define S3C2410_TCNTO(n)		(0x14 + ((n) * 0x0C))
#define S3C64XX_TINT_CSTAT		0x44

#define S3C2410_TCFG1_MUX3_MASK	(0xf << 12)
#define S3C2410_TCON_T3START	(1 << 16)
#define S3C2410_TCON_T3MANUALUPD	(1 << 17)
#define S3C2410_TCON_T3RELOAD	(1 << 19)

static void __iomem *timer_base;

static int init_timer_for_1wire(struct device *dev)
{
    unsigned long tcfg1;
    unsigned long tcfg0;
    unsigned prescale1_value;
    unsigned long pclk;
    struct clk *clk;
    int ret;

    // 从设备获取时钟
    clk = devm_clk_get(dev, "timers");
    if (IS_ERR(clk)) {
        dev_err(dev, "ERROR to get timer clock\n");
        return PTR_ERR(clk);
    }
    
    ret = clk_prepare_enable(clk);
    if (ret) {
        dev_err(dev, "ERROR to enable clock\n");
        return ret;
    }

    pclk = clk_get_rate(clk);
    dev_info(dev, "PWM clock = %ld Hz\n", pclk);

    // 获取预分频器
    tcfg0 = readl(timer_base + S3C2410_TCFG0);
    prescale1_value = (tcfg0 >> 8) & 0xFF;
    dev_info(dev, "TCFG0 = 0x%08x, prescale1_value = %u\n", (unsigned int)tcfg0, prescale1_value);

    // 计算 TCNT_FOR_SAMPLE_BIT，这是目标之一
    TCNT_FOR_SAMPLE_BIT = pclk / (prescale1_value + 1) / SAMPLE_BPS - 1;
    TCNT_FOR_FAST_LOOP  = pclk / (prescale1_value + 1) / FAST_LOOP_FEQ - 1;
    TCNT_FOR_SLOW_LOOP  = pclk / (prescale1_value + 1) / SLOW_LOOP_FEQ - 1;

    dev_info(dev, "TCNT_FOR_SAMPLE_BIT = %lu\n", TCNT_FOR_SAMPLE_BIT);
    dev_info(dev, "TCNT_FOR_FAST_LOOP = %lu\n", TCNT_FOR_FAST_LOOP);
    dev_info(dev, "TCNT_FOR_SLOW_LOOP = %lu\n", TCNT_FOR_SLOW_LOOP);

    // 选择定时器3，第二个目标
    tcfg1 = readl(timer_base + S3C2410_TCFG1);
    dev_info(dev, "TCFG1 before config = 0x%08x\n", (unsigned int)tcfg1);
    
    tcfg1 &= ~S3C2410_TCFG1_MUX3_MASK;
    writel(tcfg1, timer_base + S3C2410_TCFG1);
    
    dev_info(dev, "TCFG1 after config = 0x%08x\n", (unsigned int)readl(timer_base + S3C2410_TCFG1));

   /* // 配置定时器3的TCNTB
    writel(TCNT_FOR_SAMPLE_BIT, timer_base + S3C2410_TCNTB(3));
    dev_info(dev, "TCNTB3 = %lu\n", TCNT_FOR_SAMPLE_BIT);

    // 启用定时器3中断
    writel(0x100, timer_base + S3C64XX_TINT_CSTAT); // 启用定时器3中断

    clk_disable_unprepare(clk);
	*/
    return 0;
}

static inline void stop_timer_for_1wire(void)
{
	unsigned long tcon;
	tcon = readl(timer_base + S3C2410_TCON);
	tcon &= ~S3C2410_TCON_T3START;
	writel(tcon, timer_base + S3C2410_TCON);
}

static int err_i = 0;

static irqreturn_t timer_for_1wire_interrupt(int irq, void *dev_id)
{
	unsigned int tint;
	//dev_info(&global_pdev->dev, "Tiny4412 timer int enter\n");
	// 读取并清除中断状态
	tint = readl(timer_base + S3C64XX_TINT_CSTAT);
	if (!(tint & 0x100)) {
		// 不是定时器3中断，直接返回
		return IRQ_NONE;
	}
	// 清除中断标志
	writel(tint | 0x100, timer_base + S3C64XX_TINT_CSTAT);
	
	io_bit_count--;
	
	switch(one_wire_status) {
	case START:
		if (io_bit_count == 0) {
			io_bit_count = 16;
			one_wire_status = REQUEST;
			dev_dbg(&global_pdev->dev, "Tiny4412 State transition: START -> REQUEST\n");
		}
		break;

	case REQUEST:
		// 发送一个位
		set_pin_value(io_data & (1U << 31));
		io_data <<= 1;
		if (io_bit_count == 0) {
			io_bit_count = 2;
			one_wire_status = WAITING;
			dev_dbg(&global_pdev->dev, "Tiny4412 State transition: REQUEST -> WAITING\n");
		}
		break;
		
	case WAITING:
		if (io_bit_count == 0) {
			io_bit_count = 32;
			one_wire_status = RESPONSE;
			dev_dbg(&global_pdev->dev, "Tiny4412 State transition: WAITING -> RESPONSE\n");
		}
		if (io_bit_count == 1) {
			set_pin_as_input();
			set_pin_value(1); // 确保引脚处于高电平状态
			dev_dbg(&global_pdev->dev, "Tiny4412 Set pin as input\n");
		}
		break;
		
	case RESPONSE:
		// 获取一个位
		io_data = (io_data << 1) | get_pin_value();
		if (io_bit_count == 0) {
			io_bit_count = 2;
			one_wire_status = STOPING;
			set_pin_value(1);
			set_pin_as_output();
			one_wire_session_complete(one_wire_request, io_data);
			dev_dbg(&global_pdev->dev, "Tiny4412 State transition: RESPONSE -> STOPING\n");
		}
		break;

	case STOPING:
		if (io_bit_count == 0) {
			one_wire_status = IDLE;
			stop_timer_for_1wire();
			dev_dbg(&global_pdev->dev, "Tiny4412 State transition: STOPING -> IDLE\n");
		}
		break;
		
	default:
		stop_timer_for_1wire();
		dev_warn(&global_pdev->dev, "Tiny4412 Unknown state: %d\n", one_wire_status);
	}
	
	return IRQ_HANDLED;
}

static void start_one_wire_session(unsigned char req)
{
	unsigned long tcon;
	unsigned long flags;

	if (one_wire_status != IDLE) {
		//dev_warn(&global_pdev->dev, "Busy, current state: %d\n", one_wire_status);
		if (++err_i < 3) {
			dev_warn(&global_pdev->dev, "TCNTB=%08x, TCNTO=%08x, TINT_CSTAT=%08x\n",
					(unsigned int)readl(timer_base + S3C2410_TCNTB(3)), 
					(unsigned int)readl(timer_base + S3C2410_TCNTO(3)),
					(unsigned int)readl(timer_base + S3C64XX_TINT_CSTAT));
		}
		return;
	}

	one_wire_status = START;
	//dev_dbg(&global_pdev->dev, "State transition: IDLE -> START, req=0x%02x\n", req);

	set_pin_value(1);
	set_pin_as_output();
	
	// IDLE to START
	{
		unsigned char crc;
		crc8_init(crc);
		crc8(crc, req);
		io_data = (req << 8) + crc;
		io_data <<= 16;
	}
	
	last_req = (io_data >> 16);
	one_wire_request = req;
	io_bit_count = 1;
	set_pin_as_output();

	// 配置定时器
    writel(TCNT_FOR_SAMPLE_BIT, timer_base + S3C2410_TCNTB(3));
    
    // 手动更新TCNTB值
    tcon = readl(timer_base + S3C2410_TCON);
	tcon &= ~(0xF << 16);
    tcon |= S3C2410_TCON_T3MANUALUPD;
    writel(tcon, timer_base + S3C2410_TCON);
    
    // 清除手动更新，设置自动重载和启动
	tcon &= ~S3C2410_TCON_T3MANUALUPD;
    tcon |= S3C2410_TCON_T3START | S3C2410_TCON_T3RELOAD;
    writel(tcon, timer_base + S3C2410_TCON);
	
	local_irq_save(flags);
	writel(tcon, timer_base + S3C2410_TCON);
	set_pin_value(0); // 开始信号
	local_irq_restore(flags);

	//dev_dbg(&global_pdev->dev, "TCON = 0x%08lx, started session\n", tcon);
}

// 轮询设备
// 以下是Linux定时器而不是硬件定时器
static int exitting;
static struct timer_list one_wire_timer;

static int timer_interval = HZ / 50;

static void one_wire_timer_proc(struct timer_list *t)
{
	unsigned char req;

	if (exitting) {
		return;
	}

	if (lcd_type == 0 && total_received > 15) {
		return;
	}

	mod_timer(&one_wire_timer, jiffies + timer_interval);

	if (lcd_type == 0) {
		req = REQ_INFO;
	} else if (!backlight_init_success) {
		req = 127;
	} else if (backlight_req) {
		req = backlight_req;
		backlight_req = 0;
	} else if (has_key_data) {
		req = REQ_KEY;
	} else if (has_ts_data) {
		req = REQ_TS;
	} else {
		return;
	}

	start_one_wire_session(req);

}




static int onewire_proc_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%u %u %u %u %04X %08X\n",
			lcd_type, firmware_ver, total_received, total_error, last_req, last_res);
	return 0;
}

static int read_proc(char *buf, char **start, off_t offset, int count, int *eof, void *data)
{
	int len;
	len = sprintf(buf, "%u %u %u %u %04X %08X\n",
			lcd_type, firmware_ver, total_received, total_error, last_req, last_res);
	*eof = 1;
	return len;
}


static void test_gpio(void)
{
    int i;
    
    dev_info(&global_pdev->dev, "Testing GPIO...\n");
    
    // 测试输出模式
    set_pin_as_output();
    for (i = 0; i < 10; i++) {
        set_pin_value(1);
        mdelay(100);
        set_pin_value(0);
        mdelay(100);
    }
    
    // 测试输入模式
    set_pin_as_input();
    for (i = 0; i < 5; i++) {
        int value = get_pin_value();
        dev_info(&global_pdev->dev, "GPIO value: %d\n", value);
        mdelay(200);
    }
    
    set_pin_as_output();
    set_pin_value(1);
    
    dev_info(&global_pdev->dev, "GPIO test completed\n");
}

static int ts_1wire_probe(struct platform_device *pdev)
{
	int ret;
	struct resource *res;
	struct device *dev = &pdev->dev;
	int irq;

	// 保存全局设备指针
	global_pdev = pdev;

	// 获取GPIO
	gpio_1wire = of_get_named_gpio(dev->of_node, "tiny4412,backlight", 0);
	if (gpio_1wire < 0) {
		dev_err(dev, "Failed to get GPIO from device tree\n");
		return gpio_1wire;
	}

	ret = devm_gpio_request(dev, gpio_1wire, "onewire");
	if (ret) {
		dev_err(dev, "Failed to request GPIO %d: %d\n", gpio_1wire, ret);
		return ret;
	}
/*
	// 获取pinctrl状态
	pctrl = devm_pinctrl_get(dev);
	if (IS_ERR(pctrl)) {
		dev_err(dev, "Failed to get pinctrl\n");
		return PTR_ERR(pctrl);
	}

	pstate_in = pinctrl_lookup_state(pctrl, "backlight_in");
	if (IS_ERR(pstate_in)) {
		dev_err(dev, "Failed to get backlight_in state\n");
		return PTR_ERR(pstate_in);
	}

	pstate_out = pinctrl_lookup_state(pctrl, "backlight_out");
	if (IS_ERR(pstate_out)) {
		dev_err(dev, "Failed to get backlight_out state\n");
		return PTR_ERR(pstate_out);
	}
*/
	// 获取内存资源
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		dev_err(dev, "Failed to get memory resource\n");
		return -ENXIO;
	}

	timer_base = devm_ioremap_resource(dev, res);
	if (IS_ERR(timer_base)) {
		dev_err(dev, "Failed to map timer registers\n");
		return PTR_ERR(timer_base);
	}

	// 获取中断
	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		dev_err(dev, "Failed to get IRQ\n");
		return irq;
	}

	// 注册中断处理程序
	ret = devm_request_irq(dev, irq, timer_for_1wire_interrupt, IRQF_TRIGGER_RISING, "onewire-timer", NULL);
	if (ret) {
		dev_err(dev, "Failed to request IRQ %d: %d\n", irq, ret);
		return ret;
	}

	gpio_direction_output(gpio_1wire, 1);
	gpio_set_value(gpio_1wire, 1);
	set_pin_up();



	ret = init_timer_for_1wire(dev);
    if (ret) {
        dev_err(dev, "Failed to init timer\n");
        return ret;
    }
    
	timer_setup(&one_wire_timer, one_wire_timer_proc, 0);

	mod_timer(&one_wire_timer, jiffies + timer_interval);

	/* 启用 TINT */
	{
		unsigned int tint;
		tint = readl(timer_base + S3C64XX_TINT_CSTAT);
		tint |= 0x108;
		writel(tint, timer_base + S3C64XX_TINT_CSTAT);
	}

	return 0;
}

static int ts_1wire_remove(struct platform_device *pdev)
{
	del_timer_sync(&one_wire_timer);
	// 中断由devm管理，不需要手动释放
	return 0;
}

#ifdef CONFIG_PM
static int ts_1wire_suspend(struct device *dev)
{
	printk("ts_1wire_suspend: before \n");

	del_timer_sync(&one_wire_timer);
	// 中断由devm管理，不需要手动禁用

	printk("ts_1wire_suspend: ok \n");

	return 0;
}

static int ts_1wire_resume(struct device *dev)
{
	int ret;

	printk("ts_1wire_resume: \n");

	err_i = 0;

	lcd_type = 0;
	backlight_req = 0;
	backlight_init_success = 0;
	one_wire_status = IDLE;
	io_bit_count = 0;
	io_data = 0;
	one_wire_request = 0;
	resumed = 1;

	ret = init_timer_for_1wire(dev);
	if (ret) {
		printk(KERN_ERR "Failed to init timer on resume\n");
		return ret;
	}


	timer_setup(&one_wire_timer, one_wire_timer_proc, 0);

	mod_timer(&one_wire_timer, jiffies + timer_interval);

	/* 启用 TINT */
	{
		unsigned int tint;
		tint = readl(timer_base + S3C64XX_TINT_CSTAT);
		tint |= 0x108;
		writel(tint, timer_base + S3C64XX_TINT_CSTAT);
	}

	return 0;
}

static const struct dev_pm_ops ts_1wire_pm_ops = {
	.suspend	= ts_1wire_suspend,
	.resume		= ts_1wire_resume,
};

#endif

static const struct of_device_id ts_1wire_of_match[] = {
	{ .compatible = "tiny4412,onewire_backlight", },
	{},
};
MODULE_DEVICE_TABLE(of, ts_1wire_of_match);

static struct platform_driver ts_1wire_device_driver = {
	.probe		= ts_1wire_probe,
	.remove		= ts_1wire_remove,
	.driver		= {
		.name	= "tiny4412_1wire",
		.owner	= THIS_MODULE,
		.of_match_table = ts_1wire_of_match,

#ifdef CONFIG_PM
		.pm		= &ts_1wire_pm_ops,
#endif

	}
};

static struct notifier_block reboot_nb;

static int onewire_reboot_handler(struct notifier_block *this,
		unsigned long mode, void *cmd)
{
	backlight_req = 0x80U;
	wait_event_interruptible_timeout(bl_waitq, bl_ready, HZ / 10);
	pr_info("onewire: backlight off\n");

	return NOTIFY_DONE;
}

static int __init dev_init(void)
{
	int ret;

	ret = misc_register(&ts_misc);
	if (ret) {
		pr_err("Failed to register ts misc device\n");
		return ret;
	}
	
	ret = misc_register(&bl_misc);
	if (ret) {
		pr_err("Failed to register bl misc device\n");
		misc_deregister(&ts_misc);
		return ret;
	}


	proc_create_single("driver/one-wire-info", 0, NULL, onewire_proc_show);


	printk (TOUCH_DEVICE_NAME"\tinitialized\n");
	printk (BACKLIGHT_DEVICE_NAME"\tinitialized\n");

	reboot_nb.notifier_call = onewire_reboot_handler;
	reboot_nb.priority = 192;
	if (register_reboot_notifier(&reboot_nb)) {
		printk("onewire: failed to register reboot notifier\n");
		reboot_nb.notifier_call = NULL;
	}

	return platform_driver_register(&ts_1wire_device_driver);
}

static void __exit dev_exit(void)
{
	exitting = 1;
	platform_driver_unregister(&ts_1wire_device_driver);

	if (reboot_nb.notifier_call)
		unregister_reboot_notifier(&reboot_nb);

	remove_proc_entry("driver/one-wire-info", NULL);

	misc_deregister(&ts_misc);
	misc_deregister(&bl_misc);
}

module_init(dev_init);
module_exit(dev_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("FriendlyARM Inc.");
MODULE_DESCRIPTION("Tiny4412 one-wire host and Touch Screen Driver");
MODULE_VERSION("5.15");