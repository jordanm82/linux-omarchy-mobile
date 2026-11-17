// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm QBT ultrasonic under-display fingerprint handler (AP side)
 *
 * Copyright (c) 2016-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kfifo.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define QBT_DEV				"qbt"
#define MAX_FW_EVENTS			128
#define MT_MAX_FINGERS			10
#define MINOR_NUM_FD			0
#define MINOR_NUM_IPC			1
#define QBT_TOUCH_FD_VERSION_2		2
#define QBT_TOUCH_FD_VERSION_3		3

#define QBT_IS_WUHB_CONNECTED		100
#define QBT_SEND_KEY_EVENT		101
#define QBT_ENABLE_IPC			102
#define QBT_DISABLE_IPC			103
#define QBT_ENABLE_FD			104
#define QBT_DISABLE_FD			105
#define QBT_CONFIGURE_TOUCH_FD		106
#define QBT_ACQUIRE_WAKELOCK		107
#define QBT_RELEASE_WAKELOCK		108
#define QBT_GET_TOUCH_FD_VERSION	109
#define QBT_CONFIGURE_TOUCH_FD_V2	110
#define QBT_INTR2_TEST			111
#define QBT_CONFIGURE_TOUCH_FD_V3	112

enum qbt_finger_events {
	QBT_EVENT_FINGER_UP,
	QBT_EVENT_FINGER_DOWN,
	QBT_EVENT_FINGER_MOVE,
};

enum qbt_fw_event {
	FW_EVENT_FINGER_DOWN = 1,
	FW_EVENT_FINGER_UP = 2,
	FW_EVENT_IPC = 3,
};

struct qbt_wuhb_connected_status {
	bool is_wuhb_connected;
};

struct qbt_key_event {
	int key;
	int value;
};

struct qbt_touch_fd_version {
	int version;
};

struct qbt_touch_config_v3 {
	struct qbt_touch_fd_version version;
	bool touch_fd_enable;
	bool rad_filter_enable;
	int left;
	int top;
	int right;
	int bottom;
	int rad_x;
	int rad_y;
	bool intr2_enable;
};

struct qbt_intr2_test {
	__s32 state;
};

struct fd_event {
	struct timespec64 timestamp;
	int X;
	int Y;
	int id;
	int state;
	bool touch_valid;
};

struct fd_userspace_buf {
	uint32_t num_events;
	struct fd_event fd_events[MAX_FW_EVENTS];
};

struct ipc_event {
	enum qbt_fw_event ev;
};

struct touch_event {
	int X;
	int Y;
	int id;
	bool updated;
};

struct finger_detect_gpio {
	struct gpio_desc *gpiod;
	int irq;
	struct work_struct work;
	int last_gpio_state;
	bool event_reported;
	bool irq_enabled;
};

struct finger_detect_touch {
	struct qbt_touch_config_v3 config;
	struct qbt_touch_config_v3 up_config;
	struct work_struct work;
	struct touch_event current_events[MT_MAX_FINGERS];
	struct touch_event last_events[MT_MAX_FINGERS];
	int delta_X[MT_MAX_FINGERS];
	int delta_Y[MT_MAX_FINGERS];
	bool is_finger_in[MT_MAX_FINGERS];
	int current_slot;
	bool report_event;
};

struct fw_ipc_info {
	struct gpio_desc *gpiod;
	int irq;
	bool irq_enabled;
	struct work_struct work;
};

struct qbt_drvdata {
	struct class *qbt_class;
	struct cdev qbt_fd_cdev;
	struct cdev qbt_ipc_cdev;
	struct device *dev;
	struct gpio_desc *intr2_gpiod;
	struct input_dev *input_touch_dev;
	struct input_handler touch_handler;
	bool touch_handler_registered;
	atomic_t fd_available;
	atomic_t ipc_available;
	struct mutex mutex;
	struct mutex fd_events_mutex;
	struct mutex ipc_events_mutex;
	struct fw_ipc_info fw_ipc;
	struct finger_detect_gpio fd_gpio;
	struct finger_detect_touch fd_touch;
	uint32_t current_slot_state[MT_MAX_FINGERS];
	DECLARE_KFIFO(fd_events, struct fd_event, MAX_FW_EVENTS);
	DECLARE_KFIFO(ipc_events, struct ipc_event, MAX_FW_EVENTS);
	wait_queue_head_t read_wait_queue_fd;
	wait_queue_head_t read_wait_queue_ipc;
	bool is_wuhb_connected;
	struct fd_userspace_buf scratch_buf;
	atomic_t wakelock_acquired;
};

static void qbt_fd_report_event(struct qbt_drvdata *drvdata,
				struct fd_event *event)
{
	mutex_lock(&drvdata->fd_events_mutex);
	if (!kfifo_put(&drvdata->fd_events, *event))
		dev_err(drvdata->dev, "FD events fifo full\n");
	mutex_unlock(&drvdata->fd_events_mutex);
	wake_up_interruptible(&drvdata->read_wait_queue_fd);
}

static int qbt_touch_connect(struct input_handler *handler,
			     struct input_dev *dev,
			     const struct input_device_id *id)
{
	struct qbt_drvdata *drvdata = handler->private;
	struct input_handle *handle;
	int ret;

	if (!(dev->uniq && strncmp(dev->uniq, "google_touchscreen", 18) == 0))
		return 0;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "qbt_touch";
	ret = input_register_handle(handle);
	if (ret) {
		kfree(handle);
		return ret;
	}

	ret = input_open_device(handle);
	if (ret) {
		input_unregister_handle(handle);
		kfree(handle);
		return ret;
	}

	drvdata->input_touch_dev = handle->dev;
	return 0;
}

static void qbt_touch_disconnect(struct input_handle *handle)
{
	struct qbt_drvdata *drvdata = handle->handler->private;

	input_close_device(handle);
	input_unregister_handle(handle);
	if (drvdata->input_touch_dev == handle->dev)
		drvdata->input_touch_dev = NULL;
	kfree(handle);
}

static void qbt_touch_report_event(struct input_handle *handle,
				   unsigned int type, unsigned int code,
				   int value)
{
	struct qbt_drvdata *drvdata = handle->handler->private;
	struct finger_detect_touch *fd_touch = &drvdata->fd_touch;
	struct touch_event *event;
	int touch_width = 1;
	int display_width = 1;

	if (type != EV_SYN && type != EV_ABS)
		return;

	if (drvdata->input_touch_dev) {
		touch_width = input_abs_get_max(drvdata->input_touch_dev,
						ABS_MT_POSITION_X) + 1;
		display_width = fd_touch->config.left + fd_touch->config.right;
	}

	if (code == ABS_MT_SLOT) {
		if (!fd_touch->report_event &&
		    fd_touch->current_slot < MT_MAX_FINGERS)
			fd_touch->current_events[fd_touch->current_slot].updated = true;
		fd_touch->current_slot = value;
		fd_touch->report_event = false;
	}

	if (fd_touch->current_slot < 0 ||
	    fd_touch->current_slot >= MT_MAX_FINGERS)
		return;

	event = &fd_touch->current_events[fd_touch->current_slot];
	switch (code) {
	case ABS_MT_TRACKING_ID:
		event->id = value;
		fd_touch->report_event = false;
		break;
	case ABS_MT_POSITION_X:
		value = value * display_width / touch_width;
		event->X = abs(value);
		fd_touch->report_event = false;
		break;
	case ABS_MT_POSITION_Y:
		value = value * display_width / touch_width;
		event->Y = abs(value);
		fd_touch->report_event = false;
		break;
	case SYN_REPORT:
		event->updated = true;
		fd_touch->report_event = true;
		break;
	default:
		break;
	}

	if (fd_touch->report_event) {
		if ((!fd_touch->config.touch_fd_enable &&
		     !fd_touch->config.intr2_enable) ||
		    !drvdata->fd_gpio.irq_enabled) {
			memcpy(fd_touch->last_events, fd_touch->current_events,
			       sizeof(fd_touch->last_events));
		} else {
			pm_stay_awake(drvdata->dev);
			schedule_work(&fd_touch->work);
		}
	}
}

static const struct input_device_id qbt_touch_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_ABS) },
	},
	{},
};
MODULE_DEVICE_TABLE(input, qbt_touch_ids);

static bool qbt_touch_in_aoi(const struct touch_event *event,
			     const struct qbt_touch_config_v3 *config)
{
	return event->X >= config->left && event->X <= config->right &&
	       event->Y >= config->top && event->Y <= config->bottom;
}

static bool qbt_touch_past_radius(struct qbt_drvdata *drvdata,
				  const struct touch_event *curr,
				  const struct touch_event *last, int slot)
{
	struct qbt_touch_config_v3 *config = &drvdata->fd_touch.config;

	drvdata->fd_touch.delta_X[slot] += curr->X - last->X;
	drvdata->fd_touch.delta_Y[slot] += curr->Y - last->Y;

	if (!config->rad_filter_enable ||
	    abs(drvdata->fd_touch.delta_X[slot]) > config->rad_x ||
	    abs(drvdata->fd_touch.delta_Y[slot]) > config->rad_y) {
		drvdata->fd_touch.delta_X[slot] = 0;
		drvdata->fd_touch.delta_Y[slot] = 0;
		return true;
	}

	return false;
}

static void qbt_touch_work_func(struct work_struct *work)
{
	struct qbt_drvdata *drvdata = container_of(work, struct qbt_drvdata,
						   fd_touch.work);
	struct finger_detect_touch *fd_touch = &drvdata->fd_touch;
	struct qbt_touch_config_v3 *config = &fd_touch->config;
	struct qbt_touch_config_v3 *large_config = &fd_touch->up_config;
	struct touch_event curr, last;
	struct fd_event finger_event;
	bool intr2_state = false;
	int slot, i;

	memset(&finger_event, 0, sizeof(finger_event));
	finger_event.touch_valid = true;

	for (slot = 0; slot < MT_MAX_FINGERS; slot++) {
		bool *is_in = &fd_touch->is_finger_in[slot];
		bool in_small, in_large;

		curr = fd_touch->current_events[slot];
		fd_touch->current_events[slot].updated = false;
		if (!curr.updated)
			continue;

		last = fd_touch->last_events[slot];
		fd_touch->last_events[slot] = curr;

		if (curr.id < 0)
			finger_event.state = QBT_EVENT_FINGER_UP;
		else if (last.id < 0)
			finger_event.state = QBT_EVENT_FINGER_DOWN;
		else if (last.id == curr.id)
			finger_event.state = QBT_EVENT_FINGER_MOVE;
		else
			finger_event.state = QBT_EVENT_FINGER_DOWN;

		in_small = qbt_touch_in_aoi(&curr, config);
		in_large = qbt_touch_in_aoi(&curr, large_config);
		if (!*is_in) {
			if (!in_small || curr.id < 0)
				continue;
			finger_event.state = QBT_EVENT_FINGER_DOWN;
			*is_in = true;
		} else if (curr.id < 0) {
			*is_in = false;
		} else if (!in_large) {
			finger_event.state = QBT_EVENT_FINGER_UP;
			*is_in = false;
		}

		if (finger_event.state == QBT_EVENT_FINGER_MOVE &&
		    !qbt_touch_past_radius(drvdata, &curr, &last, slot))
			continue;

		finger_event.timestamp = ktime_to_timespec64(ktime_get());
		finger_event.id = slot;
		finger_event.X = curr.X;
		finger_event.Y = curr.Y;

		if (finger_event.state != QBT_EVENT_FINGER_MOVE) {
			drvdata->current_slot_state[slot] = finger_event.state;
			for (i = 0; i < MT_MAX_FINGERS; i++) {
				if (drvdata->current_slot_state[i] == QBT_EVENT_FINGER_DOWN) {
					intr2_state = true;
					break;
				}
			}
			if (config->intr2_enable && drvdata->intr2_gpiod)
				gpiod_set_value(drvdata->intr2_gpiod, intr2_state);
		}
		if (config->touch_fd_enable)
			qbt_fd_report_event(drvdata, &finger_event);
	}

	pm_relax(drvdata->dev);
}

static int qbt_open(struct inode *inode, struct file *file)
{
	struct qbt_drvdata *drvdata;
	int minor_no;

	if (!inode || !inode->i_cdev || !file)
		return -EINVAL;

	minor_no = iminor(inode);
	if (minor_no == MINOR_NUM_FD) {
		drvdata = container_of(inode->i_cdev, struct qbt_drvdata,
				       qbt_fd_cdev);
		if (!atomic_dec_and_test(&drvdata->fd_available)) {
			atomic_inc(&drvdata->fd_available);
			return -EBUSY;
		}
	} else if (minor_no == MINOR_NUM_IPC) {
		drvdata = container_of(inode->i_cdev, struct qbt_drvdata,
				       qbt_ipc_cdev);
		if (!atomic_dec_and_test(&drvdata->ipc_available)) {
			atomic_inc(&drvdata->ipc_available);
			return -EBUSY;
		}
	} else {
		return -EINVAL;
	}

	file->private_data = drvdata;
	return 0;
}

static int qbt_release(struct inode *inode, struct file *file)
{
	struct qbt_drvdata *drvdata = file->private_data;
	int minor_no = iminor(inode);

	if (!drvdata)
		return -EINVAL;

	if (minor_no == MINOR_NUM_FD)
		atomic_inc(&drvdata->fd_available);
	else if (minor_no == MINOR_NUM_IPC)
		atomic_inc(&drvdata->ipc_available);
	else
		return -EINVAL;

	if (atomic_xchg(&drvdata->wakelock_acquired, 0) != 0)
		pm_relax(drvdata->dev);

	return 0;
}

static int qbt_configure_touch_fd(struct qbt_drvdata *drvdata,
				  void __user *argp)
{
	struct qbt_touch_config_v3 *cfg = &drvdata->fd_touch.config;
	struct qbt_touch_fd_version ver;
	size_t copy_sz;
	int width, height;

	if (copy_from_user(&ver, argp, sizeof(ver)))
		return -EFAULT;

	if (ver.version != QBT_TOUCH_FD_VERSION_2 &&
	    ver.version != QBT_TOUCH_FD_VERSION_3)
		return -EINVAL;

	copy_sz = ver.version == QBT_TOUCH_FD_VERSION_2 ?
		  offsetof(struct qbt_touch_config_v3, intr2_enable) :
		  sizeof(*cfg);
	if (copy_from_user(cfg, argp, copy_sz))
		return -EFAULT;

	if (ver.version == QBT_TOUCH_FD_VERSION_2) {
		cfg->intr2_enable = cfg->touch_fd_enable;
		return 0;
	}

	drvdata->fd_touch.up_config = *cfg;
	width = cfg->right - cfg->left;
	height = cfg->bottom - cfg->top;
	drvdata->fd_touch.up_config.left -= width / 4;
	drvdata->fd_touch.up_config.right += width / 4;
	drvdata->fd_touch.up_config.top -= height / 4;
	drvdata->fd_touch.up_config.bottom += height / 4;

	return 0;
}

static long qbt_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qbt_drvdata *drvdata = file->private_data;
	void __user *priv_arg = (void __user *)arg;
	int rc = 0;

	if (!drvdata)
		return -EINVAL;

	mutex_lock(&drvdata->mutex);
	switch (cmd) {
	case QBT_ENABLE_IPC:
		if (!drvdata->fw_ipc.irq_enabled) {
			enable_irq(drvdata->fw_ipc.irq);
			drvdata->fw_ipc.irq_enabled = true;
		}
		break;
	case QBT_DISABLE_IPC:
		if (drvdata->fw_ipc.irq_enabled) {
			disable_irq(drvdata->fw_ipc.irq);
			drvdata->fw_ipc.irq_enabled = false;
		}
		break;
	case QBT_ENABLE_FD:
		if (drvdata->is_wuhb_connected && !drvdata->fd_gpio.irq_enabled) {
			enable_irq(drvdata->fd_gpio.irq);
			drvdata->fd_gpio.irq_enabled = true;
		}
		break;
	case QBT_DISABLE_FD:
		if (drvdata->is_wuhb_connected && drvdata->fd_gpio.irq_enabled) {
			disable_irq(drvdata->fd_gpio.irq);
			drvdata->fd_gpio.irq_enabled = false;
		}
		break;
	case QBT_IS_WUHB_CONNECTED: {
		struct qbt_wuhb_connected_status status = {
			.is_wuhb_connected = drvdata->is_wuhb_connected,
		};

		if (copy_to_user(priv_arg, &status, sizeof(status)))
			rc = -EFAULT;
		break;
	}
	case QBT_SEND_KEY_EVENT: {
		struct qbt_key_event key_event;

		if (copy_from_user(&key_event, priv_arg, sizeof(key_event)))
			rc = -EFAULT;
		break;
	}
	case QBT_CONFIGURE_TOUCH_FD:
		rc = -EINVAL;
		break;
	case QBT_ACQUIRE_WAKELOCK:
		if (atomic_inc_return(&drvdata->wakelock_acquired) == 1)
			pm_stay_awake(drvdata->dev);
		break;
	case QBT_RELEASE_WAKELOCK:
		if (atomic_read(&drvdata->wakelock_acquired) > 0 &&
		    atomic_dec_and_test(&drvdata->wakelock_acquired))
			pm_relax(drvdata->dev);
		break;
	case QBT_GET_TOUCH_FD_VERSION: {
		struct qbt_touch_fd_version version = {
			.version = QBT_TOUCH_FD_VERSION_3,
		};

		if (copy_to_user(priv_arg, &version, sizeof(version)))
			rc = -EFAULT;
		break;
	}
	case QBT_CONFIGURE_TOUCH_FD_V2:
	case QBT_CONFIGURE_TOUCH_FD_V3:
		rc = qbt_configure_touch_fd(drvdata, priv_arg);
		break;
	case QBT_INTR2_TEST: {
		struct qbt_intr2_test test;

		if (copy_from_user(&test, priv_arg, sizeof(test))) {
			rc = -EFAULT;
			break;
		}
		if (drvdata->intr2_gpiod)
			gpiod_set_value(drvdata->intr2_gpiod, !!test.state);
		break;
	}
	default:
		rc = -ENOIOCTLCMD;
		break;
	}
	mutex_unlock(&drvdata->mutex);

	return rc;
}

static unsigned int qbt_fifo_len(struct qbt_drvdata *drvdata, int minor_no)
{
	unsigned int len = 0;

	if (minor_no == MINOR_NUM_FD) {
		mutex_lock(&drvdata->fd_events_mutex);
		len = kfifo_len(&drvdata->fd_events);
		mutex_unlock(&drvdata->fd_events_mutex);
	} else if (minor_no == MINOR_NUM_IPC) {
		mutex_lock(&drvdata->ipc_events_mutex);
		len = kfifo_len(&drvdata->ipc_events);
		mutex_unlock(&drvdata->ipc_events_mutex);
	}

	return len;
}

static ssize_t qbt_read(struct file *filp, char __user *ubuf,
			size_t cnt, loff_t *ppos)
{
	struct qbt_drvdata *drvdata = filp->private_data;
	struct fd_userspace_buf *scratch_buf;
	wait_queue_head_t *waitq;
	struct ipc_event fw_event;
	unsigned int i;
	int minor_no;

	if (!drvdata)
		return -EINVAL;

	minor_no = iminor(file_inode(filp));
	scratch_buf = &drvdata->scratch_buf;

	if (minor_no == MINOR_NUM_FD) {
		if (cnt < sizeof(*scratch_buf))
			return -EINVAL;
		waitq = &drvdata->read_wait_queue_fd;
	} else if (minor_no == MINOR_NUM_IPC) {
		if (cnt < sizeof(fw_event.ev))
			return -EINVAL;
		waitq = &drvdata->read_wait_queue_ipc;
	} else {
		return -EINVAL;
	}

	while (qbt_fifo_len(drvdata, minor_no) == 0) {
		if (filp->f_flags & O_NONBLOCK)
			return -EAGAIN;
		if (wait_event_interruptible(*waitq,
					     qbt_fifo_len(drvdata, minor_no) > 0))
			return -ERESTARTSYS;
	}

	if (minor_no == MINOR_NUM_FD) {
		memset(scratch_buf, 0, sizeof(*scratch_buf));
		mutex_lock(&drvdata->fd_events_mutex);
		scratch_buf->num_events = kfifo_len(&drvdata->fd_events);
		for (i = 0; i < scratch_buf->num_events; i++) {
			if (!kfifo_get(&drvdata->fd_events,
				       &scratch_buf->fd_events[i])) {
				scratch_buf->num_events = i;
				break;
			}
		}
		if (copy_to_user(ubuf, scratch_buf, sizeof(*scratch_buf))) {
			mutex_unlock(&drvdata->fd_events_mutex);
			return -EFAULT;
		}
		mutex_unlock(&drvdata->fd_events_mutex);
	} else {
		memset(&fw_event, 0, sizeof(fw_event));
		mutex_lock(&drvdata->ipc_events_mutex);
		if (!kfifo_get(&drvdata->ipc_events, &fw_event)) {
			mutex_unlock(&drvdata->ipc_events_mutex);
			return -EAGAIN;
		}
		if (copy_to_user(ubuf, &fw_event.ev, sizeof(fw_event.ev))) {
			mutex_unlock(&drvdata->ipc_events_mutex);
			return -EFAULT;
		}
		mutex_unlock(&drvdata->ipc_events_mutex);
	}

	/* Userspace HAL expects 0 on complete event buffer read. */
	return 0;
}

static __poll_t qbt_poll(struct file *filp, struct poll_table_struct *wait)
{
	struct qbt_drvdata *drvdata = filp->private_data;
	int minor_no;
	__poll_t mask = 0;

	if (!drvdata)
		return EPOLLERR;

	minor_no = iminor(file_inode(filp));
	if (minor_no == MINOR_NUM_FD) {
		poll_wait(filp, &drvdata->read_wait_queue_fd, wait);
		if (kfifo_len(&drvdata->fd_events) > 0)
			mask |= EPOLLIN | EPOLLRDNORM;
	} else if (minor_no == MINOR_NUM_IPC) {
		poll_wait(filp, &drvdata->read_wait_queue_ipc, wait);
		if (kfifo_len(&drvdata->ipc_events) > 0)
			mask |= EPOLLIN | EPOLLRDNORM;
	} else {
		return EPOLLERR;
	}

	return mask;
}

static const struct file_operations qbt_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = qbt_ioctl,
	.open = qbt_open,
	.release = qbt_release,
	.read = qbt_read,
	.poll = qbt_poll,
};

static int qbt_dev_register(struct qbt_drvdata *drvdata)
{
	struct device *device;
	dev_t dev_no, major_no;
	int ret;

	ret = alloc_chrdev_region(&dev_no, 0, 2, QBT_DEV);
	if (ret)
		return ret;

	major_no = MAJOR(dev_no);
	cdev_init(&drvdata->qbt_fd_cdev, &qbt_fops);
	drvdata->qbt_fd_cdev.owner = THIS_MODULE;
	ret = cdev_add(&drvdata->qbt_fd_cdev, MKDEV(major_no, MINOR_NUM_FD), 1);
	if (ret)
		goto err_unreg;

	cdev_init(&drvdata->qbt_ipc_cdev, &qbt_fops);
	drvdata->qbt_ipc_cdev.owner = THIS_MODULE;
	ret = cdev_add(&drvdata->qbt_ipc_cdev, MKDEV(major_no, MINOR_NUM_IPC), 1);
	if (ret)
		goto err_del_fd;

	drvdata->qbt_class = class_create(QBT_DEV);
	if (IS_ERR(drvdata->qbt_class)) {
		ret = PTR_ERR(drvdata->qbt_class);
		goto err_del_ipc;
	}

	device = device_create(drvdata->qbt_class, NULL,
			       drvdata->qbt_fd_cdev.dev, drvdata,
			       "%s_fd", QBT_DEV);
	if (IS_ERR(device)) {
		ret = PTR_ERR(device);
		goto err_class;
	}

	device = device_create(drvdata->qbt_class, NULL,
			       drvdata->qbt_ipc_cdev.dev, drvdata,
			       "%s_ipc", QBT_DEV);
	if (IS_ERR(device)) {
		ret = PTR_ERR(device);
		goto err_destroy_fd;
	}

	return 0;

err_destroy_fd:
	device_destroy(drvdata->qbt_class, drvdata->qbt_fd_cdev.dev);
err_class:
	class_destroy(drvdata->qbt_class);
err_del_ipc:
	cdev_del(&drvdata->qbt_ipc_cdev);
err_del_fd:
	cdev_del(&drvdata->qbt_fd_cdev);
err_unreg:
	unregister_chrdev_region(MKDEV(major_no, 0), 2);
	return ret;
}

static void qbt_gpio_work_func(struct work_struct *work)
{
	struct qbt_drvdata *drvdata = container_of(work, struct qbt_drvdata,
						   fd_gpio.work);
	struct fd_event event;
	int state;

	if (!drvdata->is_wuhb_connected)
		goto out;

	state = gpiod_get_value(drvdata->fd_gpio.gpiod) ?
		QBT_EVENT_FINGER_DOWN : QBT_EVENT_FINGER_UP;
	if (drvdata->fd_gpio.event_reported &&
	    state == drvdata->fd_gpio.last_gpio_state)
		goto out;

	drvdata->fd_gpio.event_reported = true;
	drvdata->fd_gpio.last_gpio_state = state;
	memset(&event, 0, sizeof(event));
	event.state = state;
	event.touch_valid = false;
	event.timestamp = ktime_to_timespec64(ktime_get());
	qbt_fd_report_event(drvdata, &event);
out:
	pm_relax(drvdata->dev);
}

static irqreturn_t qbt_gpio_isr(int irq, void *dev_id)
{
	struct qbt_drvdata *drvdata = dev_id;

	pm_stay_awake(drvdata->dev);
	schedule_work(&drvdata->fd_gpio.work);
	return IRQ_HANDLED;
}

static void qbt_irq_report_event(struct work_struct *work)
{
	struct qbt_drvdata *drvdata = container_of(work, struct qbt_drvdata,
						   fw_ipc.work);
	struct ipc_event fw_ev = { .ev = FW_EVENT_IPC };

	mutex_lock(&drvdata->ipc_events_mutex);
	if (!kfifo_put(&drvdata->ipc_events, fw_ev))
		dev_err(drvdata->dev, "ipc events fifo full\n");
	mutex_unlock(&drvdata->ipc_events_mutex);
	wake_up_interruptible(&drvdata->read_wait_queue_ipc);
	pm_relax(drvdata->dev);
}

static irqreturn_t qbt_ipc_irq_handler(int irq, void *dev_id)
{
	struct qbt_drvdata *drvdata = dev_id;

	pm_stay_awake(drvdata->dev);
	schedule_work(&drvdata->fw_ipc.work);
	return IRQ_HANDLED;
}

static int qbt_setup_fd_gpio(struct platform_device *pdev,
			     struct qbt_drvdata *drvdata)
{
	int irq, rc;

	if (!drvdata->is_wuhb_connected)
		return 0;

	irq = gpiod_to_irq(drvdata->fd_gpio.gpiod);
	if (irq < 0)
		return irq;

	drvdata->fd_gpio.irq = irq;
	irq_set_status_flags(irq, IRQ_NOAUTOEN);
	rc = devm_request_any_context_irq(&pdev->dev, irq, qbt_gpio_isr,
					  IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
					  "qbt_finger_detect", drvdata);
	if (rc < 0)
		return rc;

	return 0;
}

static int qbt_setup_ipc_irq(struct platform_device *pdev,
			     struct qbt_drvdata *drvdata)
{
	int irq, rc;

	irq = gpiod_to_irq(drvdata->fw_ipc.gpiod);
	if (irq < 0)
		return irq;

	drvdata->fw_ipc.irq = irq;
	irq_set_status_flags(irq, IRQ_NOAUTOEN);
	rc = devm_request_threaded_irq(&pdev->dev, irq, NULL,
				       qbt_ipc_irq_handler,
				       IRQF_ONESHOT | IRQF_TRIGGER_FALLING,
				       "qbt_ipc", drvdata);
	return rc;
}

static int qbt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qbt_drvdata *drvdata;
	int slot, rc;

	drvdata = devm_kzalloc(dev, sizeof(*drvdata), GFP_KERNEL);
	if (!drvdata)
		return -ENOMEM;

	drvdata->dev = dev;
	platform_set_drvdata(pdev, drvdata);

	rc = devm_regulator_get_enable_optional(dev, "vdd");
	if (rc < 0 && rc != -ENODEV)
		return dev_err_probe(dev, rc, "failed to enable vdd supply\n");

	drvdata->fw_ipc.gpiod = devm_gpiod_get(dev, "ipc", GPIOD_IN);
	if (IS_ERR(drvdata->fw_ipc.gpiod))
		return dev_err_probe(dev, PTR_ERR(drvdata->fw_ipc.gpiod),
				     "failed to get ipc gpio\n");

	drvdata->fd_gpio.gpiod = devm_gpiod_get_optional(dev, "finger-detect",
							 GPIOD_IN);
	if (IS_ERR(drvdata->fd_gpio.gpiod))
		return dev_err_probe(dev, PTR_ERR(drvdata->fd_gpio.gpiod),
				     "failed to get finger-detect gpio\n");
	drvdata->is_wuhb_connected = !!drvdata->fd_gpio.gpiod;

	drvdata->intr2_gpiod = devm_gpiod_get_optional(dev, "intr2",
						       GPIOD_OUT_LOW);
	if (IS_ERR(drvdata->intr2_gpiod))
		return dev_err_probe(dev, PTR_ERR(drvdata->intr2_gpiod),
				     "failed to get intr2 gpio\n");

	atomic_set(&drvdata->fd_available, 1);
	atomic_set(&drvdata->ipc_available, 1);
	atomic_set(&drvdata->wakelock_acquired, 0);
	mutex_init(&drvdata->mutex);
	mutex_init(&drvdata->fd_events_mutex);
	mutex_init(&drvdata->ipc_events_mutex);
	INIT_KFIFO(drvdata->fd_events);
	INIT_KFIFO(drvdata->ipc_events);
	init_waitqueue_head(&drvdata->read_wait_queue_fd);
	init_waitqueue_head(&drvdata->read_wait_queue_ipc);
	INIT_WORK(&drvdata->fd_gpio.work, qbt_gpio_work_func);
	INIT_WORK(&drvdata->fw_ipc.work, qbt_irq_report_event);
	INIT_WORK(&drvdata->fd_touch.work, qbt_touch_work_func);
	for (slot = 0; slot < MT_MAX_FINGERS; slot++) {
		drvdata->fd_touch.current_events[slot].id = -1;
		drvdata->fd_touch.last_events[slot].id = -1;
	}
	drvdata->fd_touch.report_event = true;

	rc = qbt_setup_fd_gpio(pdev, drvdata);
	if (rc)
		return rc;

	rc = qbt_setup_ipc_irq(pdev, drvdata);
	if (rc)
		return rc;

	rc = qbt_dev_register(drvdata);
	if (rc)
		return rc;

	device_init_wakeup(dev, 1);

	drvdata->touch_handler.event = qbt_touch_report_event;
	drvdata->touch_handler.connect = qbt_touch_connect;
	drvdata->touch_handler.disconnect = qbt_touch_disconnect;
	drvdata->touch_handler.name = "qbt_touch";
	drvdata->touch_handler.id_table = qbt_touch_ids;
	drvdata->touch_handler.private = drvdata;
	rc = input_register_handler(&drvdata->touch_handler);
	if (rc)
		dev_warn(dev, "failed to register touch handler: %d\n", rc);
	else
		drvdata->touch_handler_registered = true;

	return 0;
}

static void qbt_remove(struct platform_device *pdev)
{
	struct qbt_drvdata *drvdata = platform_get_drvdata(pdev);

	if (drvdata->touch_handler_registered)
		input_unregister_handler(&drvdata->touch_handler);
	device_init_wakeup(&pdev->dev, 0);
	cancel_work_sync(&drvdata->fd_touch.work);
	cancel_work_sync(&drvdata->fd_gpio.work);
	cancel_work_sync(&drvdata->fw_ipc.work);
	device_destroy(drvdata->qbt_class, drvdata->qbt_fd_cdev.dev);
	device_destroy(drvdata->qbt_class, drvdata->qbt_ipc_cdev.dev);
	class_destroy(drvdata->qbt_class);
	cdev_del(&drvdata->qbt_fd_cdev);
	cdev_del(&drvdata->qbt_ipc_cdev);
	unregister_chrdev_region(MKDEV(MAJOR(drvdata->qbt_fd_cdev.dev), 0), 2);
	mutex_destroy(&drvdata->ipc_events_mutex);
	mutex_destroy(&drvdata->fd_events_mutex);
	mutex_destroy(&drvdata->mutex);
}

static int qbt_suspend(struct device *dev)
{
	struct qbt_drvdata *drvdata = dev_get_drvdata(dev);

	if (!mutex_trylock(&drvdata->mutex))
		return -EBUSY;

	if (drvdata->is_wuhb_connected && drvdata->fd_gpio.irq_enabled)
		enable_irq_wake(drvdata->fd_gpio.irq);
	if (drvdata->fw_ipc.irq_enabled)
		enable_irq_wake(drvdata->fw_ipc.irq);
	mutex_unlock(&drvdata->mutex);

	return 0;
}

static int qbt_resume(struct device *dev)
{
	struct qbt_drvdata *drvdata = dev_get_drvdata(dev);

	if (drvdata->is_wuhb_connected && drvdata->fd_gpio.irq_enabled)
		disable_irq_wake(drvdata->fd_gpio.irq);
	if (drvdata->fw_ipc.irq_enabled)
		disable_irq_wake(drvdata->fw_ipc.irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(qbt_pm_ops, qbt_suspend, qbt_resume);

static const struct of_device_id qbt_match[] = {
	{ .compatible = "qcom,qbt-handler" },
	{}
};
MODULE_DEVICE_TABLE(of, qbt_match);

static struct platform_driver qbt_plat_driver = {
	.probe = qbt_probe,
	.remove = qbt_remove,
	.driver = {
		.name = "qbt_handler",
		.of_match_table = qbt_match,
		.pm = pm_sleep_ptr(&qbt_pm_ops),
	},
};
module_platform_driver(qbt_plat_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Qualcomm Technologies, Inc. QBT handler");
