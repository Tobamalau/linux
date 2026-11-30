// SPDX-License-Identifier: GPL-2.0
/*
 * Clock support for ADI SC846 processor
 *
 * (C) Copyright 2026 - Analog Devices, Inc.
 *
 * Contact: Analog Devices Inc. <linux@analog.com>
 *
 */

#include <dt-bindings/clock/adi-sc5xx-clock.h>
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#include "clk.h"

static DEFINE_SPINLOCK(cdu_lock);

static struct clk *clks[ADSP_SC846_CLK_END];
static struct clk_onecell_data clk_data;

static const char *const cgu0_s1sels[] = { "cgu0_s1seldiv", "cgu0_s1selexdiv" };
static const char *const cgu1_s0sels[] = { "cgu1_s0seldiv", "cgu1_s0selexdiv" };
static const char *const cgu1_s1sels[] = { "cgu1_s1seldiv", "cgu1_s1selexdiv" };
static const char *const sharc0_sels[] = { "cclk0_0", "cclk0_1", "cclk2_0", "dummy" };
static const char *const arm_sels[] = { "cclk0_0", "cclk0_1", "cclk2_0", "dummy" };
static const char *const ddr_sels[] = { "dclk_0", "dclk_1", "dclk1_0", "dummy" };
static const char *const can_sels[] = { "oclk_0", "oclk_1", "dummy", "dummy" };
static const char *const spdif_sels[] = { "sclk1_0", "dummy", "dummy", "dummy" };
static const char *const spi_sels[] = { "sclk0_0", "oclk_0", "dummy", "dummy" };
static const char *const gige_sels[] = { "sclk0_0", "sclk0_1", "dummy", "dummy" };
static const char *const xspi1_sels[] = { "sclk0_0", "oclk_0", "sclk1_1", "dummy" };
static const char *const lp_sels[] = { "dclk_0", "cclk2_0", "dclk_1", "cclk2_1" };
static const char *const xspi0_sels[] = { "sclk0_0", "oclk_0", "sclk1_1", "dummy" };
static const char *const trace_sels[] = { "sclk0_0", "dummy", "dummy", "dummy" };
static const char *const pwm_sels[] = { "sysclk_0", "clkpwm", "dummy", "dummy" };
static const char *const mshc_sels[] = { "sclk0_0", "sysclk_1", "dummy", "dummy" };

#define SC846_S1SELEX		GENMASK(23, 16)
#define SC846_S1SELEXEN		BIT(17)
#define SC846_DIV_LOCK		BIT(31)
#define SC846_DIV_UPDT		BIT(30)
#define SC846_CLKSALGN		BIT(3)
#define SC846_PLOCK		BIT(2)
#define SC846_PLLBP		BIT(1)

static struct clk_divider s1ex;
static struct clk_mux xspi1_mux;
static void __iomem *cgu1_base;
static void __iomem *xspi0_cfg;

static bool sc846_xspi0_uses_sclk1(void)
{
	u32 cfg = readl(xspi0_cfg);

	return (cfg & BIT(CDU_EN_BIT)) && FIELD_GET(GENMASK(2, 1), cfg) == 2;
}

static int sc846_s1ex_aligned(void)
{
	u32 stat;

	return readl_poll_timeout_atomic(cgu1_base + CGU_STAT, stat,
					 !(stat & SC846_CLKSALGN), 1, 1000);
}

static int sc846_s1ex_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	unsigned long flags;
	u32 div, divex, stat;
	int val, ret;

	val = divider_get_val(rate, parent_rate, NULL, 8, CLK_DIVIDER_MAX_AT_ZERO);
	if (val < 0)
		return val;

	spin_lock_irqsave(&cdu_lock, flags);
	ret = -EBUSY;
	if (sc846_xspi0_uses_sclk1())
		goto out;
	ret = sc846_s1ex_aligned();
	if (ret)
		goto out;
	div = readl(cgu1_base + CGU_DIV);
	stat = readl(cgu1_base + CGU_STAT);
	ret = -EBUSY;
	if (!(readl(cgu1_base + CGU_CTL) & SC846_S1SELEXEN) ||
	    (stat & (SC846_PLOCK | SC846_PLLBP)) != SC846_PLOCK ||
	    (div & SC846_DIV_LOCK))
		goto out;

	/* HRM 2-10/11: update the extension divider with the PLL locked. */
	if (!(div & SC846_DIV_UPDT)) {
		writel(div | SC846_DIV_UPDT, cgu1_base + CGU_DIV);
		ret = sc846_s1ex_aligned();
		if (ret)
			goto out;
	}
	divex = readl(s1ex.reg);
	writel((divex & ~SC846_S1SELEX) | FIELD_PREP(SC846_S1SELEX, val), s1ex.reg);
	ret = sc846_s1ex_aligned();
	if (!ret && !(div & SC846_DIV_UPDT))
		writel(div, cgu1_base + CGU_DIV);
out:
	spin_unlock_irqrestore(&cdu_lock, flags);
	return ret;
}

static unsigned long sc846_s1ex_recalc(struct clk_hw *hw, unsigned long parent_rate)
{
	return clk_divider_ops.recalc_rate(hw, parent_rate);
}

static int sc846_s1ex_determine(struct clk_hw *hw, struct clk_rate_request *req)
{
	return divider_determine_rate(hw, req, NULL, 8, CLK_DIVIDER_MAX_AT_ZERO);
}

static const struct clk_ops sc846_s1ex_ops = {
	.recalc_rate = sc846_s1ex_recalc,
	.determine_rate = sc846_s1ex_determine,
	.set_rate = sc846_s1ex_set_rate,
};

static u8 sc846_xspi1_get_parent(struct clk_hw *hw)
{
	return clk_mux_ops.get_parent(hw);
}

static int sc846_xspi1_set_parent(struct clk_hw *hw, u8 index)
{
	return clk_mux_ops.set_parent(hw, index);
}

static int sc846_xspi1_determine(struct clk_hw *hw, struct clk_rate_request *req)
{
	/* Only the firmware-selected SCLK1_1 extension path may be retuned. */
	if (sc846_xspi1_get_parent(hw) != 2 ||
	    !(readl(cgu1_base + CGU_CTL) & SC846_S1SELEXEN)) {
		req->rate = req->best_parent_rate;
		return 0;
	}
	if (req->rate != req->best_parent_rate && sc846_xspi0_uses_sclk1())
		return -EBUSY;

	return clk_hw_determine_rate_no_reparent(hw, req);
}

static const struct clk_ops sc846_xspi1_ops = {
	.get_parent = sc846_xspi1_get_parent,
	.set_parent = sc846_xspi1_set_parent,
	.determine_rate = sc846_xspi1_determine,
};

static void sc846_clock_probe(struct device_node *np)
{
	void __iomem *cgu0;
	void __iomem *cgu1;
	void __iomem *cdu;
	int ret;
	int i;

	cgu0 = of_iomap(np, 0);
	if (!cgu0) {
		pr_err("Unable to remap CGU0 address (resource 0)\n");
		return;
	}

	cgu1 = of_iomap(np, 1);
	if (!cgu1) {
		pr_err("Unable to remap CGU1 address (resource 1)\n");
		return;
	}

	cdu = of_iomap(np, 2);
	if (!cdu) {
		pr_err("Unable to remap CDU address (resource 2)\n");
		return;
	}

	/* Input clock configuration */
	clks[ADSP_SC846_CLK_DUMMY] = clk_register_fixed_rate(NULL, "dummy", NULL, 0, 0);
	clks[ADSP_SC846_CLK_SYS_CLKIN0] = of_clk_get_by_name(np, "sys_clkin0");

	/* VCO output inside PLL */
	clks[ADSP_SC846_CLK_CGU0_VCO_OUT] =
	    sc5xx_cgu_pll("cgu0_vco", "sys_clkin0", cgu0 + CGU_CTL,
			  CGU_MSEL_SHIFT, CGU_MSEL_WIDTH, 0, true,
			  &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_VCO_OUT] =
	    sc5xx_cgu_pll("cgu1_vco", "sys_clkin0", cgu1 + CGU_CTL,
			  CGU_MSEL_SHIFT, CGU_MSEL_WIDTH, 0, true,
			  &cdu_lock);

	/* Final PLL output */
	clks[ADSP_SC846_CLK_CGU0_PLLCLK] =
		clk_register_fixed_factor(NULL, "cgu0_pllclk", "cgu0_vco",
					  CLK_SET_RATE_PARENT, 1, 2);
	clks[ADSP_SC846_CLK_CGU1_PLLCLK] =
		clk_register_fixed_factor(NULL, "cgu1_pllclk", "cgu1_vco",
					  CLK_SET_RATE_PARENT, 1, 2);
	/* Fixed factor clocks */
	clks[ADSP_SC846_CLK_CGU0_PLLCLK_HALF] =
		clk_register_fixed_factor(NULL, "cgu0_pllclk_half", "cgu0_pllclk",
					  CLK_SET_RATE_PARENT, 1, 2);
	clks[ADSP_SC846_CLK_CGU1_PLLCLK_HALF] =
		clk_register_fixed_factor(NULL, "cgu1_pllclk_half", "cgu1_pllclk",
					  CLK_SET_RATE_PARENT, 1, 2);
	/* Dividers from pll output */
	clks[ADSP_SC846_CLK_CGU0_CDIV] =
	    cgu_divider("cgu0_cdiv", "cgu0_pllclk_half", cgu0 + CGU_DIV, 0, 5,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_SYSCLK] =
	    cgu_divider("sysclk_0", "cgu0_pllclk_half", cgu0 + CGU_DIV, 8, 5, 0,
			&cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_DDIV] =
	    cgu_divider("cgu0_ddiv", "cgu0_pllclk_half", cgu0 + CGU_DIV, 16, 5,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_ODIV] =
	    cgu_divider("cgu0_odiv", "cgu0_pllclk_half", cgu0 + CGU_DIV, 22, 7,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_S0SELDIV] =
	    cgu_divider("cgu0_s0seldiv", "sysclk_0", cgu0 + CGU_DIV, 5, 3,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_S1SELDIV] =
	    cgu_divider("cgu0_s1seldiv", "sysclk_0", cgu0 + CGU_DIV, 13, 3,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_S1SELEXDIV] =
	    cgu_divider("cgu0_s1selexdiv", "cgu0_pllclk_half", cgu0 + CGU_DIVEX,
			16, 8, 0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_S1SEL] =
	    clk_register_mux(NULL, "cgu0_sclk1sel", cgu0_s1sels, 2,
			     CLK_SET_RATE_PARENT, cgu0 + CGU_CTL, 17, 1, 0,
			     &cdu_lock);

	/* CCLK2_0 and DCLK1_0 */
	clks[ADSP_SC846_CLK_CGU0_CCLK2_0] =
	    clk_register_fixed_factor(NULL, "cclk2_0", "cgu0_vco",
				      CLK_SET_RATE_PARENT, 1, 3);
	clks[ADSP_SC846_CLK_CGU0_DCLK1_0] =
	    clk_register_fixed_factor(NULL, "dclk1_0", "cgu0_vco",
				      CLK_SET_RATE_PARENT, 1, 5);

	clks[ADSP_SC846_CLK_CGU1_CDIV] =
	    cgu_divider("cgu1_cdiv", "cgu1_pllclk_half", cgu1 + CGU_DIV, 0, 5,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_SYSCLK] =
	    cgu_divider("sysclk_1", "cgu1_pllclk_half", cgu1 + CGU_DIV, 8, 5, 0,
			&cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_DDIV] =
	    cgu_divider("cgu1_ddiv", "cgu1_pllclk_half", cgu1 + CGU_DIV, 16, 5,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_ODIV] =
	    cgu_divider("cgu1_odiv", "cgu1_pllclk_half", cgu1 + CGU_DIV, 22, 7,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_S0SELDIV] =
	    cgu_divider("cgu1_s0seldiv", "sysclk_1", cgu1 + CGU_DIV, 5, 3,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_S1SELDIV] =
	    cgu_divider("cgu1_s1seldiv", "sysclk_1", cgu1 + CGU_DIV, 13, 3,
			0, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_S0SELEXDIV] =
	    cgu_divider("cgu1_s0selexdiv", "cgu1_pllclk_half", cgu1 + CGU_DIVEX,
			0, 8, 0, &cdu_lock);
	cgu1_base = cgu1;
	xspi0_cfg = cdu + CDU_CFG10;
	s1ex.reg = cgu1 + CGU_DIVEX;
	s1ex.shift = 16;
	s1ex.width = 8;
	s1ex.flags = CLK_DIVIDER_MAX_AT_ZERO;
	/* Rate requests stop at the divider, never at the shared PLL. */
	s1ex.hw.init = CLK_HW_INIT("cgu1_s1selexdiv", "cgu1_pllclk_half", &sc846_s1ex_ops, 0);
	clks[ADSP_SC846_CLK_CGU1_S1SELEXDIV] = clk_register(NULL, &s1ex.hw);
	clks[ADSP_SC846_CLK_CGU1_S0SEL] =
	    clk_register_mux(NULL, "cgu1_sclk0sel", cgu1_s0sels, 2,
			     CLK_SET_RATE_PARENT, cgu1 + CGU_CTL, 16, 1, 0,
			     &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_S1SEL] =
	    clk_register_mux(NULL, "cgu1_sclk1sel", cgu1_s1sels, 2,
			     CLK_SET_RATE_PARENT | CLK_SET_RATE_NO_REPARENT,
			     cgu1 + CGU_CTL, 17, 1, 0,
			     &cdu_lock);

	/* CCLK2_1 and DCLK1_1 */
	clks[ADSP_SC846_CLK_CGU1_CCLK2_1] =
	    clk_register_fixed_factor(NULL, "cclk2_1", "cgu1_vco",
				      CLK_SET_RATE_PARENT, 1, 3);
	clks[ADSP_SC846_CLK_CGU1_DCLK1_1] =
	    clk_register_fixed_factor(NULL, "dclk1_1", "cgu1_vco",
				      CLK_SET_RATE_PARENT, 1, 5);

	/* Gates to enable CGU outputs */
	clks[ADSP_SC846_CLK_CGU0_CCLK0] = cgu_gate("cclk0_0", "cgu0_cdiv",
						   cgu0 + CGU_CCBF_DIS, 0,
						   &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_OCLK] = cgu_gate("oclk_0", "cgu0_odiv",
						  cgu0 + CGU_SCBF_DIS, 3, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_DCLK] = cgu_gate("dclk_0", "cgu0_ddiv",
						  cgu0 + CGU_SCBF_DIS, 2, &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_SCLK1] =
	    cgu_gate("sclk1_0", "cgu0_sclk1sel", cgu0 + CGU_SCBF_DIS, 1,
		     &cdu_lock);
	clks[ADSP_SC846_CLK_CGU0_SCLK0] =
	    cgu_gate("sclk0_0", "cgu0_s0seldiv", cgu0 + CGU_SCBF_DIS, 0,
		     &cdu_lock);

	clks[ADSP_SC846_CLK_CGU1_CCLK0] = cgu_gate("cclk0_1", "cgu1_cdiv",
						   cgu1 + CGU_CCBF_DIS, 0,
						   &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_OCLK] =
	    cgu_gate("oclk_1", "cgu1_odiv", cgu1 + CGU_SCBF_DIS, 3,
		     &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_DCLK] =
	    cgu_gate("dclk_1", "cgu1_ddiv", cgu1 + CGU_SCBF_DIS, 2,
		     &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_SCLK1] =
	    cgu_gate("sclk1_1", "cgu1_sclk1sel", cgu1 + CGU_SCBF_DIS, 1,
		     &cdu_lock);
	clks[ADSP_SC846_CLK_CGU1_SCLK0] =
	    cgu_gate("sclk0_1", "cgu1_sclk0sel", cgu1 + CGU_SCBF_DIS, 0,
		     &cdu_lock);

	/* CDU output muxes */
	clks[ADSP_SC846_CLK_SHARC0_SEL] = cdu_mux("sharc0_sel", cdu + CDU_CFG0,
						  sharc0_sels, &cdu_lock);
	clks[ADSP_SC846_CLK_ARM0_SEL] = cdu_mux("arm0_sel", cdu + CDU_CFG1,
						arm_sels, &cdu_lock);
	clks[ADSP_SC846_CLK_CDU_DDR_SEL] = cdu_mux("ddr_sel", cdu + CDU_CFG3,
						   ddr_sels, &cdu_lock);
	clks[ADSP_SC846_CLK_CAN_SEL] = cdu_mux("can_sel", cdu + CDU_CFG4,
					       can_sels, &cdu_lock);
	clks[ADSP_SC846_CLK_SPDIF_SEL] = cdu_mux("spdif_sel", cdu + CDU_CFG5,
						 spdif_sels, &cdu_lock);
	clks[ADSP_SC846_CLK_SPI_SEL] = cdu_mux("spi_sel", cdu + CDU_CFG6,
					       spi_sels, &cdu_lock);
	clks[ADSP_SC846_CLK_GIGE_SEL] = cdu_mux("gige_sel", cdu + CDU_CFG7,
						gige_sels, &cdu_lock);
	xspi1_mux.reg = cdu + CDU_CFG8;
	xspi1_mux.shift = CDU_MUX_SHIFT;
	xspi1_mux.mask = GENMASK(CDU_MUX_WIDTH - 1, 0);
	xspi1_mux.lock = &cdu_lock;
	xspi1_mux.hw.init = CLK_HW_INIT_PARENTS("xspi1_sel", xspi1_sels,
					       &sc846_xspi1_ops, CLK_SET_RATE_PARENT);
	clks[ADSP_SC846_CLK_XSPI1_SEL] = clk_register(NULL, &xspi1_mux.hw);
	clks[ADSP_SC846_CLK_LP_SEL] = cdu_mux("lp_sel", cdu + CDU_CFG9, lp_sels,
					      &cdu_lock);
	clks[ADSP_SC846_CLK_XSPI0_SEL] =
		clk_register_mux(NULL, "xspi0_sel", xspi0_sels, ARRAY_SIZE(xspi0_sels),
				 0, cdu + CDU_CFG10, CDU_MUX_SHIFT, CDU_MUX_WIDTH, 0, &cdu_lock);
	clks[ADSP_SC846_CLK_TRACE_SEL] = cdu_mux("trace_sel", cdu + CDU_CFG12,
						 trace_sels, &cdu_lock);
	clks[ADSP_SC846_CLK_PWM_SEL] = cdu_mux("pwm_sel", cdu + CDU_CFG13,
					       pwm_sels, &cdu_lock);
	clks[ADSP_SC846_CLK_MSHC_SEL] = cdu_mux("mshc_sel", cdu + CDU_CFG14,
						mshc_sels, &cdu_lock);

	/* CDU output enable gates */
	clks[ADSP_SC846_CLK_SHARC0] = cdu_gate("sharc0", "sharc0_sel",
						cdu + CDU_CFG0, CLK_IS_CRITICAL,
						&cdu_lock);
	clks[ADSP_SC846_CLK_ARM0] = cdu_gate("arm0", "arm0_sel", cdu + CDU_CFG1,
					     CLK_IS_CRITICAL, &cdu_lock);
	clks[ADSP_SC846_CLK_CDU_DDR] = cdu_gate("cdu_ddr", "ddr_sel",
						cdu + CDU_CFG3, CLK_IS_CRITICAL, &cdu_lock);
	clks[ADSP_SC846_CLK_CAN] = cdu_gate("can", "can_sel", cdu + CDU_CFG4, 0,
					    &cdu_lock);
	clks[ADSP_SC846_CLK_SPDIF] = cdu_gate("spdif", "spdif_sel",
					      cdu + CDU_CFG5, 0, &cdu_lock);
	clks[ADSP_SC846_CLK_SPI] = cdu_gate("spi", "spi_sel", cdu + CDU_CFG6, 0,
					    &cdu_lock);
	clks[ADSP_SC846_CLK_GIGE] = cdu_gate("gige", "gige_sel", cdu + CDU_CFG7,
					     0, &cdu_lock);
	clks[ADSP_SC846_CLK_XSPI1] = cdu_gate("xspi1", "xspi1_sel",
					      cdu + CDU_CFG8, 0, &cdu_lock);
	clks[ADSP_SC846_CLK_LP] = cdu_gate("lp", "lp_sel", cdu + CDU_CFG9, 0,
					   &cdu_lock);
	clks[ADSP_SC846_CLK_XSPI0] = cdu_gate("xspi0", "xspi0_sel",
					      cdu + CDU_CFG10, 0, &cdu_lock);
	clks[ADSP_SC846_CLK_TRACE] = cdu_gate("trace", "trace_sel",
					      cdu + CDU_CFG12, 0, &cdu_lock);
	clks[ADSP_SC846_CLK_PWM] = cdu_gate("pwm", "pwm_sel", cdu + CDU_CFG13,
					    0, &cdu_lock);
	clks[ADSP_SC846_CLK_MSHC] = cdu_gate("mshc", "mshc_sel",
					     cdu + CDU_CFG14, 0, &cdu_lock);

	ret = cdu_check_clocks(clks, ARRAY_SIZE(clks));
	if (ret)
		goto cleanup;

	clk_data.clks = clks;
	clk_data.clk_num = ARRAY_SIZE(clks);
	ret = of_clk_add_provider(np, of_clk_src_onecell_get, &clk_data);
	if (ret < 0) {
		pr_err("Failed to register SoC clock information\n");
		goto cleanup;
	}

	return;

cleanup:
	for (i = 0; i < ARRAY_SIZE(clks); i++)
		clk_unregister(clks[i]);
}

static const struct of_device_id adi_sc846_clock_of_match[] = {
	{ .compatible = "adi,sc846-clocks" },
	{ }
};
MODULE_DEVICE_TABLE(of, adi_sc846_clock_of_match);

CLK_OF_DECLARE(sc846_clocks, "adi,sc846-clocks", sc846_clock_probe);

MODULE_AUTHOR("Analog Devices Inc.");
MODULE_DESCRIPTION("ADI SC846 Clock Driver");
MODULE_LICENSE("GPL v2");
