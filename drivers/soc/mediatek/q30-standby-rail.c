// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xelex Q30 (Zinwa P26) Standby Rail Power Management Driver
 *
 * Bootloader (LK) initializes GPIO 50 HIGH via dtbo gpio_init_default, which
 * leaves an unused ~20.0 mA board rail quiescent load active across s2idle.
 * Keep GPIO 50 HIGH (stock-identical) whenever the system is awake and gate it
 * LOW strictly across late system suspend (s2idle / deep sleep), restoring it
 * HIGH in resume_early before device resume callbacks run.
 */

#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

static bool enable = true;
module_param(enable, bool, 0644);
MODULE_PARM_DESC(enable, "Gate Q30 GPIO 50 standby rail low during s2idle");

struct q30_standby_rail {
	struct gpio_desc *rail_gpiod;
	bool rail_gated;
};

static void q30_standby_rail_restore(struct q30_standby_rail *priv)
{
	if (!priv || !priv->rail_gpiod)
		return;

	gpiod_direction_output(priv->rail_gpiod, 1);
	priv->rail_gated = false;
}

static int __maybe_unused q30_standby_rail_suspend_late(struct device *dev)
{
	struct q30_standby_rail *priv = dev_get_drvdata(dev);

	if (!priv || !priv->rail_gpiod || !READ_ONCE(enable))
		return 0;

	gpiod_direction_output(priv->rail_gpiod, 0);
	priv->rail_gated = true;
	return 0;
}

static int __maybe_unused q30_standby_rail_resume_early(struct device *dev)
{
	struct q30_standby_rail *priv = dev_get_drvdata(dev);

	if (priv && priv->rail_gated)
		q30_standby_rail_restore(priv);

	return 0;
}

static int q30_standby_rail_probe(struct platform_device *pdev)
{
	struct q30_standby_rail *priv;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->rail_gpiod = devm_gpiod_get(&pdev->dev, "rail", GPIOD_OUT_HIGH);
	if (IS_ERR(priv->rail_gpiod))
		return dev_err_probe(&pdev->dev, PTR_ERR(priv->rail_gpiod),
				     "failed to acquire standby rail GPIO\n");

	platform_set_drvdata(pdev, priv);
	dev_info(&pdev->dev, "Q30 standby rail s2idle gating initialized\n");
	return 0;
}

static int q30_standby_rail_remove(struct platform_device *pdev)
{
	struct q30_standby_rail *priv = platform_get_drvdata(pdev);

	q30_standby_rail_restore(priv);
	return 0;
}

static void q30_standby_rail_shutdown(struct platform_device *pdev)
{
	struct q30_standby_rail *priv = platform_get_drvdata(pdev);

	q30_standby_rail_restore(priv);
}

static const struct dev_pm_ops q30_standby_rail_pm_ops = {
	SET_LATE_SYSTEM_SLEEP_PM_OPS(q30_standby_rail_suspend_late,
				     q30_standby_rail_resume_early)
};

static const struct of_device_id q30_standby_rail_of_match[] = {
	{ .compatible = "xelex,q30-standby-rail" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, q30_standby_rail_of_match);

static struct platform_driver q30_standby_rail_driver = {
	.probe = q30_standby_rail_probe,
	.remove = q30_standby_rail_remove,
	.shutdown = q30_standby_rail_shutdown,
	.driver = {
		.name = "q30-standby-rail",
		.of_match_table = q30_standby_rail_of_match,
		.pm = &q30_standby_rail_pm_ops,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(q30_standby_rail_driver);

MODULE_DESCRIPTION("Xelex Q30 Standby Rail Power Management Driver");
MODULE_LICENSE("GPL v2");
