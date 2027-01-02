// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm Type-C port backend (1st gen)
 *
 * GEN1 predates the standalone PM8150B-style Type-C register block.
 * Its CC/role controls live in the USBIN peripheral, while the PD PHY
 * is a separate PMIC peripheral.
 */

#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/usb/tcpm.h>

#include "qcom_pmic_typec.h"
#include "qcom_pmic_typec_port.h"
#include "qcom_pmic_typec_port_gen1.h"

/* USBIN Type-C status */
#define TYPEC_STATUS_1_REG				0x0b
#define  UFP_TYPEC_MASK					GENMASK(7, 5)
#define  UFP_TYPEC_RDSTD				BIT(7)
#define  UFP_TYPEC_RD1P5				BIT(6)
#define  UFP_TYPEC_RD3P0				BIT(5)

#define TYPEC_STATUS_2_REG				0x0c
#define  DFP_TYPEC_MASK					GENMASK(3, 0)
#define  DFP_RD_OPEN					BIT(3)
#define  DFP_RD_RA_VCONN				BIT(2)
#define  DFP_RD_RD					BIT(1)
#define  DFP_RA_RA					BIT(0)

#define TYPEC_STATUS_4_REG				0x0e
#define  UFP_DFP_MODE_STATUS				BIT(7)
#define  TYPEC_VBUS_STATUS				BIT(6)
#define  TYPEC_VBUS_ERROR				BIT(5)
#define  TYPEC_DEBOUNCE_DONE				BIT(4)
#define  CC_ORIENTATION					BIT(1)
#define  CC_ATTACHED					BIT(0)

/* USBIN Type-C configuration */
#define TYPEC_CFG_REG					0x58
#define  TYPEC_OR_U_USB					BIT(0)
#define  VCONN_OC_CFG					BIT(1)
#define  FACTORY_MODE_DETECTION_EN			BIT(5)

#define TYPEC_CFG_2_REG					0x59
#define  EN_80UA_180UA_CUR_SOURCE			BIT(0)
#define  EN_TRY_SOURCE_MODE				BIT(3)
#define  VCONN_SOFTSTART_CFG_MASK			GENMASK(5, 4)
#define  DFP_CC_1P4V_OR_1P6V				BIT(6)

#define TYPEC_CFG_3_REG					0x5a
#define  EN_TRYSINK_MODE				BIT(2)
#define  EN_LEGACY_CABLE_IRQ_MASK			GENMASK(6, 5)

#define TYPEC_INTRPT_ENB_REG				0x67
#define  VBUS_ERROR_INT_EN				BIT(5)
#define  DEBOUNCE_DONE_INT_EN				BIT(3)
#define  CCSTATE_CHANGE_INT_EN				BIT(2)
#define  VBUS_DEASSERT_INT_EN				BIT(1)
#define  VBUS_ASSERT_INT_EN				BIT(0)

#define TYPEC_SW_CTRL_REG				0x68
#define  VCONN_EN_ORIENTATION				BIT(6)
#define  VCONN_EN_SRC					BIT(4)
#define  VCONN_EN_VALUE					BIT(3)
#define  POWER_ROLE_CMD_MASK				GENMASK(2, 0)
#define  UFP_EN_CMD					BIT(2)
#define  DFP_EN_CMD					BIT(1)
#define  TYPEC_DISABLE_CMD				BIT(0)

/* GEN1 TYPEC_PBS_WA_BIT workaround used by the downstream SMB2 driver. */
#define MISC_BASE_OFFSET				0x300
#define SEC_ACCESS_OFFSET				0xd0
#define SEC_ACCESS_MAGIC				0xa5
#define TM_IO_DTEST4_SEL				0xe9
#define PBS_CRUDE_SENSOR_ENABLE				0xa5

/* Interrupt numbers */
#define PMIC_TYPEC_CHANGE_IRQ				0x0

struct gen1_typec_port {
	struct device		*dev;
	struct tcpm_port	*tcpm_port;
	struct regmap		*regmap;
	u32			base;
	int			irq;

	struct regulator	*vbus;
	bool			vbus_enabled;
	bool			vbus_present;
	bool			vbus_valid;
	bool			disable_factory_mode;
	bool			stay_src_on_vconn_oc;
	bool			max_vconn_softstart;
	bool			dfp_cc_1p6v;
	bool			disable_hw_trysink;
	bool			disable_legacy_cable_irq;
	struct mutex		lock; /* serializes register RMW and VBUS state */
};

const struct pmic_typec_port_resources gen1_port_res = {
	.nr_irqs = 1,
	.irq_params = {
		{
			.irq_name = "type-c-change",
			.virq = PMIC_TYPEC_CHANGE_IRQ,
		},
	},
};

/*
 * Failure of this workaround write is non-fatal and
 * we can continue with the role transition.
 */
static void gen1_typec_pbs_wa(struct gen1_typec_port *port, bool sink)
{
	unsigned int val = sink ? 0 : PBS_CRUDE_SENSOR_ENABLE;
	unsigned int misc_base = port->base + MISC_BASE_OFFSET;
	int ret;

	ret = regmap_write(port->regmap, misc_base + SEC_ACCESS_OFFSET,
			   SEC_ACCESS_MAGIC);
	if (!ret)
		ret = regmap_write(port->regmap,
				   misc_base + TM_IO_DTEST4_SEL, val);
	if (!ret) {
		dev_dbg(port->dev, "pbs_wa: sink=%d -> TM_IO_DTEST4_SEL=0x%02x\n",
			sink, val);
		return;
	}

	dev_warn(port->dev,
		 "failed to update GEN1 Type-C PBS workaround: %d\n",
		 ret);
}

static int gen1_typec_set_power_role(struct gen1_typec_port *port,
				     unsigned int role)
{
	int ret;

	dev_dbg(port->dev, "set_power_role: role=0x%x\n", role);
	gen1_typec_pbs_wa(port, role == UFP_EN_CMD);

	ret = regmap_update_bits(port->regmap,
				 port->base + TYPEC_SW_CTRL_REG,
				 POWER_ROLE_CMD_MASK, role);
	if (ret)
		dev_err(port->dev, "failed to set Type-C power role: %d\n", ret);

	return ret;
}

static int gen1_typec_get_vbus(struct tcpc_dev *tcpc)
{
	struct pmic_typec *tcpm = tcpc_to_tcpm(tcpc);
	struct gen1_typec_port *port = tcpm->pmic_typec_port;
	unsigned int status;
	int ret;

	mutex_lock(&port->lock);
	ret = regmap_read(port->regmap, port->base +
			  TYPEC_STATUS_4_REG, &status);
	if (ret)
		ret = port->vbus_enabled;
	else
		ret = port->vbus_enabled || !!(status & TYPEC_VBUS_STATUS);
	mutex_unlock(&port->lock);

	return ret;
}

static int gen1_typec_set_vbus(struct tcpc_dev *tcpc, bool on, bool sink)
{
	struct pmic_typec *tcpm = tcpc_to_tcpm(tcpc);
	struct gen1_typec_port *port = tcpm->pmic_typec_port;
	bool changed = false;
	int ret = 0;

	if (!port->vbus)
		return 0;

	mutex_lock(&port->lock);

	dev_dbg(port->dev, "set_vbus: on=%d sink=%d cur=%d\n",
		 on, sink, port->vbus_enabled);

	if (port->vbus_enabled == on)
		goto out;

	if (on)
		ret = regulator_enable(port->vbus);
	else
		ret = regulator_disable(port->vbus);

	if (!ret) {
		port->vbus_enabled = on;
		changed = true;
	}

out:
	mutex_unlock(&port->lock);

	/*
	 * set_vbus() may run during tcpm_register_port() before port_start()
	 * provides tcpm_port. Once registered, notify TCPM whenever the
	 * source regulator actually changes state. get_vbus() also accounts
	 * for vbus_enabled when GEN1 does not reflect sourced VBUS in
	 * TYPEC_VBUS_STATUS.
	 */
	if (changed && port->tcpm_port)
		tcpm_vbus_change(port->tcpm_port);

	return ret;
}

static int gen1_typec_get_cc(struct tcpc_dev *tcpc,
			     enum typec_cc_status *cc1,
			     enum typec_cc_status *cc2)
{
	struct pmic_typec *tcpm = tcpc_to_tcpm(tcpc);
	struct gen1_typec_port *port = tcpm->pmic_typec_port;
	enum typec_cc_status active = TYPEC_CC_OPEN;
	unsigned int status1, status2, status4;
	bool orientation_cc2;
	int ret;

	*cc1 = TYPEC_CC_OPEN;
	*cc2 = TYPEC_CC_OPEN;

	mutex_lock(&port->lock);

	ret = regmap_read(port->regmap, port->base +
			  TYPEC_STATUS_4_REG, &status4);
	if (ret)
		goto out;

	if (!(status4 & CC_ATTACHED))
		goto out;

	/*
	 * CC is not stable until tCCDebounce has elapsed. TCPM ignores
	 * -EBUSY and the DEBOUNCE_DONE interrupt triggers a new read.
	 */
	if (!(status4 & TYPEC_DEBOUNCE_DONE)) {
		ret = -EBUSY;
		goto out;
	}

	ret = regmap_read(port->regmap, port->base +
			  TYPEC_STATUS_1_REG, &status1);
	if (ret)
		goto out;

	ret = regmap_read(port->regmap, port->base +
			  TYPEC_STATUS_2_REG, &status2);
	if (ret)
		goto out;

	orientation_cc2 = !!(status4 & CC_ORIENTATION);

	if (status4 & UFP_DFP_MODE_STATUS) {
		dev_dbg(port->dev, "get_cc DFP: status2=0x%02x status4=0x%02x\n",
			status2, status4);
		/* Local port is DFP/source; decode the partner's Rd/Ra. */
		switch (status2 & DFP_TYPEC_MASK) {
		case DFP_RA_RA:
			*cc1 = TYPEC_CC_RA;
			*cc2 = TYPEC_CC_RA;
			goto out;
		case DFP_RD_RD:
			*cc1 = TYPEC_CC_RD;
			*cc2 = TYPEC_CC_RD;
			goto out;
		case DFP_RD_RA_VCONN:
			active = TYPEC_CC_RD;
			*cc1 = TYPEC_CC_RA;
			*cc2 = TYPEC_CC_RA;
			break;
		case DFP_RD_OPEN:
			active = TYPEC_CC_RD;
			break;
		default:
			dev_dbg(port->dev, "unhandled GEN1 DFP status %#x\n",
				status2);
			goto out;
		}
	} else {
		/* Local port is UFP/sink; decode the partner's advertised Rp. */
		switch (status1 & UFP_TYPEC_MASK) {
		case UFP_TYPEC_RDSTD:
			active = TYPEC_CC_RP_DEF;
			break;
		case UFP_TYPEC_RD1P5:
			active = TYPEC_CC_RP_1_5;
			break;
		case UFP_TYPEC_RD3P0:
			active = TYPEC_CC_RP_3_0;
			break;
		default:
			dev_dbg(port->dev, "unhandled GEN1 UFP status %#x\n",
				status1);
			goto out;
		}
	}

	if (orientation_cc2)
		*cc2 = active;
	else
		*cc1 = active;

out:
	mutex_unlock(&port->lock);
	return ret;
}

static int gen1_typec_set_cc(struct tcpc_dev *tcpc,
			     enum typec_cc_status cc)
{
	struct pmic_typec *tcpm = tcpc_to_tcpm(tcpc);
	struct gen1_typec_port *port = tcpm->pmic_typec_port;
	unsigned int role;
	unsigned int rp_current = 0;
	int ret;

	switch (cc) {
	case TYPEC_CC_OPEN:
		role = TYPEC_DISABLE_CMD;
		break;
	case TYPEC_CC_RD:
		role = UFP_EN_CMD;
		break;
	case TYPEC_CC_RP_DEF:
		role = DFP_EN_CMD;
		rp_current = 0;
		break;
	case TYPEC_CC_RP_1_5:
	case TYPEC_CC_RP_3_0:
		/*
		 * GEN1 can only source 80 uA (default) or 180 uA (1.5 A).
		 * Advertise 1.5 A for 3.0 A requests, TCPM ignores set_cc()
		 * errors and would otherwise keep a stale Rp.
		 */
		role = DFP_EN_CMD;
		rp_current = EN_80UA_180UA_CUR_SOURCE;
		break;
	default:
		return -EINVAL;
	}

	dev_dbg(port->dev, "set_cc: cc=%d role=0x%x rp_current=0x%x\n",
		 cc, role, rp_current);

	mutex_lock(&port->lock);

	if (role == DFP_EN_CMD) {
		ret = regmap_update_bits(port->regmap,
					 port->base + TYPEC_CFG_2_REG,
					 EN_80UA_180UA_CUR_SOURCE,
					 rp_current);
		if (ret)
			goto out;
	}

	ret = gen1_typec_set_power_role(port, role);

out:
	dev_dbg(port->dev, "set_cc: cc=%d ret=%d\n", cc, ret);
	mutex_unlock(&port->lock);
	return ret;
}

static int gen1_typec_set_polarity(struct tcpc_dev *tcpc,
				   enum typec_cc_polarity polarity)
{
	/* USB PHY orientation is handled outside this PMIC Type-C block. */
	return 0;
}

static int gen1_typec_set_vconn(struct tcpc_dev *tcpc, bool on)
{
	struct pmic_typec *tcpm = tcpc_to_tcpm(tcpc);
	struct gen1_typec_port *port = tcpm->pmic_typec_port;
	unsigned int status4, orientation, mask, val;
	int ret;

	mutex_lock(&port->lock);

	ret = regmap_read(port->regmap, port->base +
			  TYPEC_STATUS_4_REG, &status4);
	if (ret)
		goto out;

	dev_dbg(port->dev, "set_vconn: on=%d status4=0x%02x\n", on, status4);

	/* VCONN is driven on the inactive CC pin. */
	orientation = (status4 & CC_ORIENTATION) ?
		      0 : VCONN_EN_ORIENTATION;

	if (on) {
		mask = VCONN_EN_ORIENTATION | VCONN_EN_VALUE;
		val = orientation | VCONN_EN_VALUE;
	} else {
		mask = VCONN_EN_VALUE;
		val = 0;
	}

	ret = regmap_update_bits(port->regmap,
				 port->base + TYPEC_SW_CTRL_REG,
				 mask, val);

out:
	mutex_unlock(&port->lock);
	return ret;
}

static int gen1_typec_start_toggling(struct tcpc_dev *tcpc,
				     enum typec_port_type port_type,
				     enum typec_cc_status cc)
{
	struct pmic_typec *tcpm = tcpc_to_tcpm(tcpc);
	struct gen1_typec_port *port = tcpm->pmic_typec_port;
	unsigned int role;
	unsigned int try_src = 0;
	unsigned int try_snk = 0;
	int ret;

	switch (port_type) {
	case TYPEC_PORT_SRC:
		role = DFP_EN_CMD;
		break;
	case TYPEC_PORT_SNK:
		role = UFP_EN_CMD;
		break;
	case TYPEC_PORT_DRP:
		role = 0;
		/*
		 * Keep hardware Try.SNK enabled by default, like the
		 * PM8150B backend.  Boards that let TCPM own Try.SNK/Try.SRC
		 * in software can opt out through DT.
		 */
		try_snk = port->disable_hw_trysink ? 0 : EN_TRYSINK_MODE;
		break;
	default:
		return -EINVAL;
	}

	dev_dbg(port->dev,
		 "start_toggling: port_type=%d role=0x%x try_src=%d try_snk=%d\n",
		 port_type, role, try_src, try_snk);

	mutex_lock(&port->lock);

	ret = regmap_update_bits(port->regmap,
				 port->base + TYPEC_CFG_2_REG,
				 EN_TRY_SOURCE_MODE, try_src);
	if (ret)
		goto out;

	ret = regmap_update_bits(port->regmap,
				 port->base + TYPEC_CFG_3_REG,
				 EN_TRYSINK_MODE, try_snk);
	if (ret)
		goto out;

	/* Disable first so the state machine restarts toggling. */
	ret = gen1_typec_set_power_role(port, TYPEC_DISABLE_CMD);
	if (ret)
		goto out;

	ret = gen1_typec_set_power_role(port, role);

out:
	dev_dbg(port->dev, "start_toggling: ret=%d\n", ret);
	mutex_unlock(&port->lock);
	return ret;
}

static irqreturn_t gen1_typec_irq(int irq, void *data)
{
	struct gen1_typec_port *port = data;
	unsigned int status4;
	bool vbus;
	bool vbus_changed = false;

	/*
	 * GEN1 exposes a single aggregate Type-C change interrupt. Always
	 * notify TCPM of CC changes. Only generate a VBUS event when the
	 * hardware VBUS state changes, or on the first observation so TCPM
	 * can establish the initial vSafe0V state.
	 */
	mutex_lock(&port->lock);

	if (!regmap_read(port->regmap, port->base +
			 TYPEC_STATUS_4_REG, &status4)) {
		dev_dbg(port->dev, "irq: status4=0x%02x vbus=%d->%d\n",
			 status4, port->vbus_present,
			 !!(status4 & TYPEC_VBUS_STATUS));
		if (status4 & TYPEC_VBUS_ERROR)
			dev_warn_ratelimited(port->dev, "Type-C VBUS error\n");

		vbus = !!(status4 & TYPEC_VBUS_STATUS);

		if (!port->vbus_valid || vbus != port->vbus_present) {
			port->vbus_present = vbus;
			port->vbus_valid = true;
			vbus_changed = true;
		}
	}

	mutex_unlock(&port->lock);

	if (port->tcpm_port) {
		if (vbus_changed)
			tcpm_vbus_change(port->tcpm_port);

		tcpm_cc_change(port->tcpm_port);
	}

	return IRQ_HANDLED;
}

static int gen1_typec_apply_policy(struct gen1_typec_port *port)
{
	unsigned int cfg_mask, cfg2_mask, cfg3_mask;
	int ret;

	/*
	 * TYPE_C_OR_U_USB == 0 selects the Type-C state machine on GEN1.
	 */
	cfg_mask = TYPEC_OR_U_USB;
	if (port->disable_factory_mode)
		cfg_mask |= FACTORY_MODE_DETECTION_EN;
	if (port->stay_src_on_vconn_oc)
		cfg_mask |= VCONN_OC_CFG;
	ret = regmap_update_bits(port->regmap,
				 port->base + TYPEC_CFG_REG,
				 cfg_mask, 0);
	if (ret)
		return ret;

	cfg2_mask = 0;
	if (port->max_vconn_softstart)
		cfg2_mask |= VCONN_SOFTSTART_CFG_MASK;
	if (port->dfp_cc_1p6v)
		cfg2_mask |= DFP_CC_1P4V_OR_1P6V;
	if (cfg2_mask) {
		ret = regmap_update_bits(port->regmap,
					 port->base + TYPEC_CFG_2_REG,
					 cfg2_mask, cfg2_mask);
		if (ret)
			return ret;
	}

	cfg3_mask = 0;
	if (port->disable_hw_trysink)
		cfg3_mask |= EN_TRYSINK_MODE;
	if (port->disable_legacy_cable_irq)
		cfg3_mask |= EN_LEGACY_CABLE_IRQ_MASK;
	if (cfg3_mask) {
		ret = regmap_update_bits(port->regmap,
					 port->base + TYPEC_CFG_3_REG,
					 cfg3_mask, 0);
		if (ret)
			return ret;
	}

	return 0;
}

static int gen1_typec_port_start(struct pmic_typec *tcpm,
				 struct tcpm_port *tcpm_port)
{
	struct gen1_typec_port *port = tcpm->pmic_typec_port;
	unsigned int irq_mask;
	int ret;

	dev_dbg(port->dev, "port_start: enabling GEN1 Type-C state machine\n");

	/*
	 * GEN1 exposes a single aggregate type-c-change interrupt, the
	 * handler re-reads TYPEC_STATUS_4 to find out what changed.
	 */
	irq_mask = CCSTATE_CHANGE_INT_EN | DEBOUNCE_DONE_INT_EN |
		   VBUS_ASSERT_INT_EN | VBUS_DEASSERT_INT_EN |
		   VBUS_ERROR_INT_EN;

	ret = regmap_write(port->regmap,
			   port->base + TYPEC_INTRPT_ENB_REG,
			   irq_mask);
	if (ret)
		return ret;

	/* Select software control for VCONN, initially disabled. */
	ret = regmap_update_bits(port->regmap,
				 port->base + TYPEC_SW_CTRL_REG,
				 VCONN_EN_SRC | VCONN_EN_VALUE,
				 VCONN_EN_SRC);
	if (ret)
		return ret;

	port->tcpm_port = tcpm_port;
	enable_irq(port->irq);
	dev_dbg(port->dev, "port_start: complete (irq_mask=0x%x)\n", irq_mask);

	return 0;
}

static void gen1_typec_port_stop(struct pmic_typec *tcpm)
{
	struct gen1_typec_port *port = tcpm->pmic_typec_port;

	dev_dbg(port->dev, "port_stop\n");
	disable_irq(port->irq);
	port->tcpm_port = NULL;
}

int qcom_pmic_typec_gen1_port_probe(struct platform_device *pdev,
				    struct pmic_typec *tcpm,
				    const struct pmic_typec_port_resources *res,
				    struct regmap *regmap,
				    u32 base)
{
	struct device *dev = &pdev->dev;
	struct gen1_typec_port *port;
	struct fwnode_handle *connector;
	int ret;

	if (!res->nr_irqs || res->nr_irqs > PMIC_TYPEC_MAX_IRQS)
		return -EINVAL;

	dev_dbg(dev, "gen1 port probe: start (base=0x%x)\n", base);

	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	connector = device_get_named_child_node(dev, "connector");
	if (!connector)
		return -EINVAL;

	port->vbus = devm_of_regulator_get_optional(dev,
						    to_of_node(connector),
						    "vbus");
	fwnode_handle_put(connector);
	if (IS_ERR(port->vbus)) {
		if (PTR_ERR(port->vbus) != -ENODEV)
			return PTR_ERR(port->vbus);
		port->vbus = NULL;
	}

	port->irq = platform_get_irq_byname(pdev,
					    res->irq_params[0].irq_name);
	if (port->irq < 0)
		return port->irq;

	port->dev = dev;
	port->regmap = regmap;
	port->base = base;
	port->disable_factory_mode =
		of_property_read_bool(dev->of_node,
				      "qcom,disable-factory-mode");
	port->stay_src_on_vconn_oc =
		of_property_read_bool(dev->of_node,
				      "qcom,stay-src-on-vconn-oc");
	port->max_vconn_softstart =
		of_property_read_bool(dev->of_node,
				      "qcom,max-vconn-softstart");
	port->dfp_cc_1p6v =
		of_property_read_bool(dev->of_node,
				      "qcom,dfp-cc-1p6v-threshold");
	port->disable_hw_trysink =
		of_property_read_bool(dev->of_node,
				      "qcom,disable-hw-trysink");
	port->disable_legacy_cable_irq =
		of_property_read_bool(dev->of_node,
				      "qcom,disable-legacy-cable-irq");
	mutex_init(&port->lock);

	ret = devm_request_threaded_irq(dev, port->irq, NULL,
					gen1_typec_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					res->irq_params[0].irq_name, port);
	if (ret)
		return ret;

	tcpm->pmic_typec_port = port;

	tcpm->tcpc.get_vbus = gen1_typec_get_vbus;
	tcpm->tcpc.set_vbus = gen1_typec_set_vbus;
	tcpm->tcpc.get_cc = gen1_typec_get_cc;
	tcpm->tcpc.set_cc = gen1_typec_set_cc;
	tcpm->tcpc.set_polarity = gen1_typec_set_polarity;
	tcpm->tcpc.set_vconn = gen1_typec_set_vconn;
	tcpm->tcpc.start_toggling = gen1_typec_start_toggling;

	tcpm->port_start = gen1_typec_port_start;
	tcpm->port_stop = gen1_typec_port_stop;

	/*
	 * Apply board Type-C policy before TCPM can drive the port: the
	 * state machine is queued from tcpm_register_port(), which runs after
	 * this probe returns, whereas port_start() runs after registration.
	 */
	ret = gen1_typec_apply_policy(port);
	if (ret)
		return ret;

	dev_dbg(dev, "gen1 port probe: complete (irq=%d, vbus_reg=%s)\n",
		 port->irq, port->vbus ? "yes" : "no");
	return 0;
}
