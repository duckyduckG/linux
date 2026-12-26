// SPDX-License-Identifier: GPL-2.0-only
/*
 * elan-qsee - load and drive an Elan SPI fingerprint trusted application
 * via Qualcomm QSEECOM.
 *
 * Copyright (C) 2026 Aman <duckyduckg65@gmail.com>
 *
 * TrustZone owns the sensor's SPI bus; Linux controls power, reset, and
 * interrupt GPIOs, loads the signed TA named by firmware-name, answers QSEE
 * TIME (0x0b) in-kernel, and forwards QSEE FS (0x0a) and GPFS (0x7000)
 * host-service callbacks to a root-only userspace worker.
 */
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/time.h>
#include <linux/time64.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>

#include <uapi/linux/elan_qsee.h>

#define ELAN_FS_LISTENER_ID	0x0a
#define ELAN_FS_LISTENER_SIZE	ELAN_QSEE_LISTENER_SIZE
#define ELAN_GPFS_LISTENER_ID	0x7000
#define ELAN_GPFS_LISTENER_SIZE	(504 * 1024)
#define ELAN_TIME_LISTENER_ID	0x0b
#define ELAN_TIME_LISTENER_SIZE	(20 * 1024)
#define ELAN_LISTENER_SLOTS	3
#define ELAN_LISTENER_MAX_SIZE	ELAN_GPFS_LISTENER_SIZE

#define ELAN_HDR_SIZE		16
#define ELAN_SH_SIZE		0x10000
#define ELAN_TIMEOUT_MS		5000

struct elan_qsee {
	struct device *dev;
	struct miscdevice cmd_misc;
	struct miscdevice lst_misc;
	struct gpio_desc *reset;
	struct gpio_desc *irq;
	struct regulator *vdd;
	bool vdd_on;
	int irq_num;

	struct mutex cmd_lock;
	struct qcom_tzmem_pool *pool;
	u8 *sh;

	wait_queue_head_t irq_wq;
	bool irq_seen;

	struct mutex lst_lock;
	struct completion lst_done;
	wait_queue_head_t lst_wq;
	void *lst_buf[ELAN_LISTENER_SLOTS];
	size_t lst_size[ELAN_LISTENER_SLOTS];
	u32 lst_id[ELAN_LISTENER_SLOTS];
	int lst_active;
	bool lst_pending;
	bool lst_taken;
	bool lst_registered[ELAN_LISTENER_SLOTS];
	bool lst_open;
	int lst_status;

	atomic_t open_count;
	wait_queue_head_t open_wq;
	bool removing;

	u32 app_id;
	bool started;
	bool irq_wake_enabled;
	bool irq_disabled;
};

static int elan_listener_serve(u32 id, void *priv);

static void elan_hw_reset(struct elan_qsee *d, u32 low_ms, u32 high_ms)
{
	if (!low_ms)
		low_ms = 5;
	if (!high_ms)
		high_ms = 50;
	if (low_ms > 500)
		low_ms = 500;
	if (high_ms > 500)
		high_ms = 500;

	/* DT reset-gpios is GPIO_ACTIVE_LOW: logical 1 = asserted LOW */
	gpiod_set_value_cansleep(d->reset, 1);
	msleep(low_ms);
	gpiod_set_value_cansleep(d->reset, 0);
	msleep(high_ms);
}

static int elan_transfer(struct elan_qsee *d, struct elan_qsee_cmd *c)
{
	u32 hdr[4];
	int ret;

	if (c->data_len > ELAN_QSEE_MAX_DATA)
		return -EINVAL;

	mutex_lock(&d->cmd_lock);
	memset(d->sh, 0, ELAN_HDR_SIZE + c->data_len);
	hdr[0] = c->cmd_id;
	hdr[1] = c->data_len;
	hdr[2] = c->param1;
	hdr[3] = c->param2;
	memcpy(d->sh, hdr, ELAN_HDR_SIZE);
	if (c->data_len)
		memcpy(d->sh + ELAN_HDR_SIZE, c->data, c->data_len);

	/*
	 * Matches Android QSEECom_send_cmd in fingerprint.elan.so:
	 * req = sh (size = data_len + 16), rsp = sh + 16 (size = data_len).
	 */
	ret = qcom_scm_qseecom_app_send_cb(d->app_id,
					   d->sh, ELAN_HDR_SIZE + c->data_len,
					   d->sh + ELAN_HDR_SIZE, c->data_len,
					   elan_listener_serve, d);
	if (!ret && c->data_len) {
		memcpy(c->data, d->sh + ELAN_HDR_SIZE, c->data_len);
		if (c->data_len >= sizeof(s32))
			memcpy(&c->status, c->data, sizeof(s32));
		else
			c->status = 0;
	} else {
		c->status = ret;
	}
	dev_dbg(d->dev, "cmd=%#x len=%#x p1=%#x p2=%#x scm=%d status=%d\n",
		c->cmd_id, c->data_len, c->param1, c->param2, ret, c->status);
	mutex_unlock(&d->cmd_lock);
	return ret;
}

static int elan_cmd_open(struct inode *inode, struct file *file)
{
	struct elan_qsee *d = container_of(file->private_data, struct elan_qsee, cmd_misc);

	file->private_data = d;
	atomic_inc(&d->open_count);
	return 0;
}

static int elan_cmd_release(struct inode *inode, struct file *file)
{
	struct elan_qsee *d = file->private_data;

	if (atomic_dec_and_test(&d->open_count))
		wake_up_all(&d->open_wq);
	return 0;
}

static long elan_cmd_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct elan_qsee *d = file->private_data;
	void __user *argp = (void __user *)arg;

	switch (cmd) {
	case ELAN_QSEE_IOC_CMD: {
		struct elan_qsee_cmd *c;
		int ret;

		c = memdup_user(argp, sizeof(*c));
		if (IS_ERR(c))
			return PTR_ERR(c);
		ret = elan_transfer(d, c);
		if (copy_to_user(argp, c, sizeof(*c)))
			ret = ret ? ret : -EFAULT;
		kfree(c);
		return ret;
	}
	case ELAN_QSEE_IOC_WAIT_IRQ: {
		struct elan_qsee_irq q;
		long left;

		if (copy_from_user(&q, argp, sizeof(q)))
			return -EFAULT;
		if (!q.timeout_ms) {
			bool seen = xchg(&d->irq_seen, false);

			q.pending = (seen || gpiod_get_value_cansleep(d->irq) > 0) ? 1 : 0;
			return copy_to_user(argp, &q, sizeof(q)) ? -EFAULT : 0;
		}
		if (gpiod_get_value_cansleep(d->irq) > 0)
			WRITE_ONCE(d->irq_seen, true);
		left = wait_event_interruptible_timeout(d->irq_wq,
							READ_ONCE(d->irq_seen),
							msecs_to_jiffies(q.timeout_ms));
		q.pending = xchg(&d->irq_seen, false) ? 1 : 0;
		if (copy_to_user(argp, &q, sizeof(q)))
			return -EFAULT;
		return left < 0 ? left : 0;
	}
	case ELAN_QSEE_IOC_RESET: {
		struct elan_qsee_reset r;

		if (copy_from_user(&r, argp, sizeof(r)))
			return -EFAULT;
		elan_hw_reset(d, r.pulse_low_ms, r.wait_high_ms);
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static __poll_t elan_cmd_poll(struct file *file, poll_table *wait)
{
	struct elan_qsee *d = file->private_data;

	poll_wait(file, &d->irq_wq, wait);
	if (READ_ONCE(d->irq_seen))
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

static const struct file_operations elan_cmd_fops = {
	.owner = THIS_MODULE,
	.open = elan_cmd_open,
	.release = elan_cmd_release,
	.unlocked_ioctl = elan_cmd_ioctl,
	.poll = elan_cmd_poll,
	.llseek = noop_llseek,
};

static int elan_listener_slot(u32 id)
{
	if (id == ELAN_FS_LISTENER_ID)
		return 0;
	if (id == ELAN_GPFS_LISTENER_ID)
		return 1;
	if (id == ELAN_TIME_LISTENER_ID)
		return 2;
	return -1;
}

static int elan_time_serve(struct elan_qsee *d)
{
	int slot = elan_listener_slot(ELAN_TIME_LISTENER_ID);
	u32 *b, cmd;
	struct timespec64 ts;
	u64 ms;

	if (slot < 0 || !d->lst_buf[slot] || d->lst_size[slot] < 44)
		return -EINVAL;
	b = d->lst_buf[slot];
	cmd = b[0];
	ktime_get_real_ts64(&ts);
	memset(d->lst_buf[slot], 0, d->lst_size[slot]);
	b[0] = cmd;
	if (ts.tv_sec < 0 || ts.tv_nsec < 0 || ts.tv_nsec >= NSEC_PER_SEC) {
		b[1] = (u32)-1;
		b[3] = (u32)-1;
		return 0;
	}
	ms = (u64)ts.tv_sec * 1000u + (u64)ts.tv_nsec / 1000000u;
	switch (cmd) {
	case 0x303: {
		struct tm tm;

		time64_to_tm(ts.tv_sec, 0, &tm);
		b[1] = tm.tm_sec;
		b[2] = tm.tm_min;
		b[3] = tm.tm_hour;
		b[4] = tm.tm_mday;
		b[5] = tm.tm_mon;
		b[6] = tm.tm_year;
		b[7] = tm.tm_wday;
		b[8] = tm.tm_yday;
		b[9] = 0;
		b[10] = 0;
		break;
	}
	case 0x304:
		memcpy(&b[1], &ms, sizeof(ms));
		break;
	case 0x306:
		b[1] = 0;
		break;
	case 0x302:
	case 0x305:
	case 3:
	default:
		if (ts.tv_sec <= U32_MAX) {
			b[1] = (u32)ts.tv_sec;
			b[2] = (u32)ts.tv_nsec;
			b[3] = 0;
			memcpy(&b[4], &ms, sizeof(ms));
		} else {
			b[3] = (u32)-1;
		}
		break;
	}
	return 0;
}

static int elan_listener_serve(u32 id, void *priv)
{
	struct elan_qsee *d = priv;
	unsigned long left;
	int slot = elan_listener_slot(id);

	dev_dbg(d->dev, "listener cb id=%#x slot=%d lst_open=%d\n",
		id, slot, READ_ONCE(d->lst_open));

	if (id == ELAN_TIME_LISTENER_ID)
		return elan_time_serve(d);
	if (slot < 0)
		return -EINVAL;
	if (d->removing || !READ_ONCE(d->lst_open))
		return -EIO;

	mutex_lock(&d->lst_lock);
	reinit_completion(&d->lst_done);
	d->lst_active = slot;
	d->lst_pending = true;
	d->lst_taken = false;
	d->lst_status = -EIO;
	mutex_unlock(&d->lst_lock);
	wake_up_interruptible(&d->lst_wq);

	left = wait_for_completion_timeout(&d->lst_done,
					   msecs_to_jiffies(ELAN_TIMEOUT_MS));
	mutex_lock(&d->lst_lock);
	d->lst_pending = false;
	mutex_unlock(&d->lst_lock);
	if (!left) {
		dev_warn(d->dev, "listener %#x timed out\n", id);
		return -ETIMEDOUT;
	}
	return d->lst_status;
}

static int elan_lst_open(struct inode *inode, struct file *file)
{
	struct elan_qsee *d = container_of(file->private_data, struct elan_qsee, lst_misc);

	mutex_lock(&d->lst_lock);
	if (d->lst_open) {
		mutex_unlock(&d->lst_lock);
		return -EBUSY;
	}
	d->lst_open = true;
	mutex_unlock(&d->lst_lock);
	file->private_data = d;
	atomic_inc(&d->open_count);
	return 0;
}

static int elan_lst_release(struct inode *inode, struct file *file)
{
	struct elan_qsee *d = file->private_data;

	WRITE_ONCE(d->lst_open, false);
	complete_all(&d->lst_done);
	wake_up_interruptible(&d->lst_wq);
	if (atomic_dec_and_test(&d->open_count))
		wake_up_all(&d->open_wq);
	return 0;
}

static ssize_t elan_lst_read(struct file *file, char __user *ubuf, size_t n,
			     loff_t *pos)
{
	struct elan_qsee *d = file->private_data;
	struct elan_qsee_listener_hdr hdr;
	int slot;

	if (wait_event_interruptible(d->lst_wq,
				     (d->lst_pending && !d->lst_taken) ||
				     d->removing))
		return -ERESTARTSYS;
	if (d->removing)
		return -ENODEV;
	if (n < sizeof(hdr))
		return -EINVAL;

	mutex_lock(&d->lst_lock);
	if (!d->lst_pending || d->lst_taken) {
		mutex_unlock(&d->lst_lock);
		return -EAGAIN;
	}
	slot = d->lst_active;
	if (n < sizeof(hdr) + d->lst_size[slot]) {
		mutex_unlock(&d->lst_lock);
		return -EINVAL;
	}
	hdr.id = d->lst_id[slot];
	hdr.size = d->lst_size[slot];
	if (copy_to_user(ubuf, &hdr, sizeof(hdr)) ||
	    copy_to_user(ubuf + sizeof(hdr), d->lst_buf[slot],
			 d->lst_size[slot])) {
		mutex_unlock(&d->lst_lock);
		return -EFAULT;
	}
	d->lst_taken = true;
	mutex_unlock(&d->lst_lock);
	return sizeof(hdr) + d->lst_size[slot];
}

static ssize_t elan_lst_write(struct file *file, const char __user *ubuf, size_t n,
			      loff_t *pos)
{
	struct elan_qsee *d = file->private_data;
	struct elan_qsee_listener_reply reply;
	int slot;

	if (n < sizeof(reply) || n - sizeof(reply) > ELAN_LISTENER_MAX_SIZE)
		return -EINVAL;
	if (copy_from_user(&reply, ubuf, sizeof(reply)))
		return -EFAULT;

	mutex_lock(&d->lst_lock);
	slot = d->lst_active;
	if (!d->lst_pending || !d->lst_taken || reply.id != d->lst_id[slot] ||
	    n - sizeof(reply) > d->lst_size[slot] ||
	    copy_from_user(d->lst_buf[slot], ubuf + sizeof(reply),
			   n - sizeof(reply))) {
		mutex_unlock(&d->lst_lock);
		return -EINVAL;
	}
	d->lst_status = reply.status;
	mutex_unlock(&d->lst_lock);
	complete(&d->lst_done);
	return n;
}

static __poll_t elan_lst_poll(struct file *file, poll_table *wait)
{
	struct elan_qsee *d = file->private_data;

	poll_wait(file, &d->lst_wq, wait);
	if (d->lst_pending && !d->lst_taken)
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

static const struct file_operations elan_lst_fops = {
	.owner = THIS_MODULE,
	.open = elan_lst_open,
	.release = elan_lst_release,
	.read = elan_lst_read,
	.write = elan_lst_write,
	.poll = elan_lst_poll,
	.llseek = noop_llseek,
};

static irqreturn_t elan_irq_thread(int irq, void *data)
{
	struct elan_qsee *d = data;

	if (device_may_wakeup(d->dev))
		pm_wakeup_event(d->dev, 2000);
	WRITE_ONCE(d->irq_seen, true);
	wake_up_interruptible(&d->irq_wq);
	return IRQ_HANDLED;
}

static void elan_free_buffers(struct elan_qsee *d)
{
	int i;

	for (i = 0; i < ELAN_LISTENER_SLOTS; i++) {
		if (d->lst_buf[i]) {
			qcom_tzmem_free(d->lst_buf[i]);
			d->lst_buf[i] = NULL;
		}
	}
	if (d->sh) {
		qcom_tzmem_free(d->sh);
		d->sh = NULL;
	}
}

static int elan_listener_setup(struct elan_qsee *d)
{
	/* GPFS first so its buffer keeps the 1 MiB-aligned pool base. */
	static const int order[ELAN_LISTENER_SLOTS] = { 1, 0, 2 };
	int k, i, ret;

	d->lst_id[0] = ELAN_FS_LISTENER_ID;
	d->lst_size[0] = ELAN_FS_LISTENER_SIZE;
	d->lst_id[1] = ELAN_GPFS_LISTENER_ID;
	d->lst_size[1] = ELAN_GPFS_LISTENER_SIZE;
	d->lst_id[2] = ELAN_TIME_LISTENER_ID;
	d->lst_size[2] = ELAN_TIME_LISTENER_SIZE;

	for (k = 0; k < ELAN_LISTENER_SLOTS; k++) {
		i = order[k];
		d->lst_buf[i] = qcom_tzmem_alloc(d->pool, d->lst_size[i], GFP_KERNEL);
		if (!d->lst_buf[i]) {
			ret = -ENOMEM;
			goto err;
		}
		memset(d->lst_buf[i], 0, d->lst_size[i]);
		qcom_scm_qseecom_listener_unregister(d->lst_id[i]);
		ret = qcom_scm_qseecom_listener_register(d->lst_id[i],
							 d->lst_buf[i],
							 d->lst_size[i]);
		if (ret) {
			if (i == 0)
				goto err;
			dev_warn(d->dev, "cannot register listener %#x: %d\n",
				 d->lst_id[i], ret);
			qcom_tzmem_free(d->lst_buf[i]);
			d->lst_buf[i] = NULL;
			continue;
		}
		d->lst_registered[i] = true;
	}
	return 0;

err:
	elan_free_buffers(d);
	return ret;
}

static int elan_probe(struct platform_device *pdev)
{
	struct elan_qsee *d;
	const char *firmware;
	const struct firmware *fw;
	int ret;

	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = &pdev->dev;
	platform_set_drvdata(pdev, d);
	mutex_init(&d->cmd_lock);
	mutex_init(&d->lst_lock);
	init_completion(&d->lst_done);
	init_waitqueue_head(&d->irq_wq);
	init_waitqueue_head(&d->lst_wq);
	init_waitqueue_head(&d->open_wq);
	atomic_set(&d->open_count, 0);

	d->reset = devm_gpiod_get(&pdev->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(d->reset))
		return dev_err_probe(&pdev->dev, PTR_ERR(d->reset), "no reset GPIO\n");
	d->irq = devm_gpiod_get(&pdev->dev, "interrupt", GPIOD_IN);
	if (IS_ERR(d->irq))
		return dev_err_probe(&pdev->dev, PTR_ERR(d->irq), "no interrupt GPIO\n");
	d->irq_num = gpiod_to_irq(d->irq);
	if (d->irq_num < 0)
		return d->irq_num;
	ret = devm_request_threaded_irq(&pdev->dev, d->irq_num, NULL,
					elan_irq_thread,
					IRQF_ONESHOT | IRQF_TRIGGER_RISING,
					"elan-qsee", d);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "cannot request IRQ\n");

	d->vdd = devm_regulator_get_optional(&pdev->dev, "vdd");
	if (IS_ERR(d->vdd)) {
		if (PTR_ERR(d->vdd) != -ENODEV)
			return dev_err_probe(&pdev->dev, PTR_ERR(d->vdd), "cannot get vdd\n");
		d->vdd = NULL;
	} else {
		ret = regulator_enable(d->vdd);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "cannot enable vdd\n");
		d->vdd_on = true;
	}

	ret = device_property_read_string(&pdev->dev, "firmware-name", &firmware);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "no firmware-name\n");
		goto err_vdd;
	}

	{
		struct qcom_tzmem_pool_config cfg = {
			.policy = QCOM_TZMEM_POLICY_STATIC,
			.initial_size = 2 * 1024 * 1024,
			.max_size = 2 * 1024 * 1024,
		};

		d->pool = devm_qcom_tzmem_pool_new(&pdev->dev, &cfg);
		if (IS_ERR(d->pool)) {
			ret = PTR_ERR(d->pool);
			goto err_vdd;
		}
	}

	ret = elan_listener_setup(d);
	if (ret)
		goto err_vdd;

	d->sh = qcom_tzmem_alloc(d->pool, ELAN_SH_SIZE, GFP_KERNEL);
	if (!d->sh) {
		ret = -ENOMEM;
		goto err_listener;
	}

	ret = request_firmware(&fw, firmware, &pdev->dev);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "cannot load %s\n", firmware);
		goto err_listener;
	}
	ret = qcom_scm_qseecom_app_start(fw->data, 0, fw->size, &d->app_id,
					 elan_listener_serve, d);
	release_firmware(fw);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "cannot start %s\n", firmware);
		goto err_listener;
	}
	d->started = true;
	dev_info(&pdev->dev, "%s started, app id %u\n", firmware, d->app_id);

	d->cmd_misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "elan_qsee",
		.fops = &elan_cmd_fops,
		.mode = 0600,
	};
	d->lst_misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "elan_qsee_listener",
		.fops = &elan_lst_fops,
		.mode = 0600,
	};
	ret = misc_register(&d->cmd_misc);
	if (ret)
		goto err_started;
	ret = misc_register(&d->lst_misc);
	if (ret)
		goto err_cmd;

	device_init_wakeup(&pdev->dev,
			   of_property_read_bool(pdev->dev.of_node, "wakeup-source"));
	return 0;

err_cmd:
	misc_deregister(&d->cmd_misc);
err_started:
	if (d->started)
		qcom_scm_qseecom_app_shutdown(d->app_id);
err_listener:
	for (int i = 0; i < ELAN_LISTENER_SLOTS; i++)
		if (d->lst_registered[i])
			qcom_scm_qseecom_listener_unregister(d->lst_id[i]);
	elan_free_buffers(d);
err_vdd:
	if (d->vdd_on)
		regulator_disable(d->vdd);
	return ret;
}

static void elan_remove(struct platform_device *pdev)
{
	struct elan_qsee *d = platform_get_drvdata(pdev);

	d->removing = true;
	wake_up_interruptible(&d->lst_wq);
	complete_all(&d->lst_done);
	misc_deregister(&d->cmd_misc);
	misc_deregister(&d->lst_misc);
	wait_event(d->open_wq, atomic_read(&d->open_count) == 0);
	if (d->started)
		qcom_scm_qseecom_app_shutdown(d->app_id);
	for (int i = 0; i < ELAN_LISTENER_SLOTS; i++)
		if (d->lst_registered[i])
			qcom_scm_qseecom_listener_unregister(d->lst_id[i]);
	elan_free_buffers(d);
	if (d->vdd_on)
		regulator_disable(d->vdd);
}

static int elan_suspend(struct device *dev)
{
	struct elan_qsee *d = dev_get_drvdata(dev);

	if (device_may_wakeup(dev) && d->started) {
		if (!enable_irq_wake(d->irq_num))
			d->irq_wake_enabled = true;
	} else {
		disable_irq(d->irq_num);
		d->irq_disabled = true;
		if (d->vdd_on) {
			regulator_disable(d->vdd);
			d->vdd_on = false;
		}
	}

	return 0;
}

static int elan_resume(struct device *dev)
{
	struct elan_qsee *d = dev_get_drvdata(dev);
	int ret = 0;

	if (d->irq_wake_enabled) {
		disable_irq_wake(d->irq_num);
		d->irq_wake_enabled = false;
	}
	if (d->irq_disabled) {
		if (d->vdd && !d->vdd_on) {
			ret = regulator_enable(d->vdd);
			if (ret)
				return ret;
			d->vdd_on = true;
		}
		enable_irq(d->irq_num);
		d->irq_disabled = false;
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(elan_pm_ops, elan_suspend, elan_resume);

static const struct of_device_id elan_of_match[] = {
	{ .compatible = "elan,efsa614r" },
	{}
};
MODULE_DEVICE_TABLE(of, elan_of_match);

static struct platform_driver elan_driver = {
	.probe = elan_probe,
	.remove = elan_remove,
	.driver = {
		.name = "elan-qsee",
		.pm = pm_sleep_ptr(&elan_pm_ops),
		.of_match_table = elan_of_match,
	},
};
module_platform_driver(elan_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Elan QSEECOM fingerprint trusted-application loader and client");
MODULE_AUTHOR("Aman <duckyduckg65@gmail.com>");
