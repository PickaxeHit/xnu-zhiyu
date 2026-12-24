/*
 * SPDX-License-Identifier: APSL-2.0
 * Copyright (c) 2026 yzddmr6.
 *
 * Pure inline C helpers and SM8750/PMK8550 hardware register models for unified PDC wakeup
 * (Hall GPIO 97, PMK8550 RTC alarm, PMK8550 PON power key) over ArmCpu SPIs and SPMI PIC v7.
 * Sources (Linux erhai-v1.0.2):
 *   - drivers/irqchip/qcom-pdc.c & arch/arm64/boot/dts/qcom/sm8750.dtsi (pdc@b220000, spi_cfg@164400f0)
 *   - drivers/pinctrl/qcom/pinctrl-sm8750.c & pinctrl-msm.c (TLMM INTR_CFG wakeup_enable_bit)
 *   - drivers/spmi/spmi-pmic-arb.c (pmic_arb_v7 PIC OWNER_ACC_STATUS / CHNLS / qpnpint)
 *   - drivers/rtc/rtc-pm8xxx.c (pmk8350_regs) & drivers/input/misc/pm8941-pwrkey.c
 */

#ifndef _ARM64_SM8750_PDC_H_
#define _ARM64_SM8750_PDC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* SM8750 PDC v3.2 (sm8750.dtsi pdc@b220000, drivers/irqchip/qcom-pdc.c pdc_v3_2) */
#define SM8750_PDC_BASE_PA           0x0B220000ULL
#define SM8750_PDC_SIZE              0x10000u
#define SM8750_PDC_SPI_CFG_PAGE_PA   0x16440000ULL /* page containing 0x164400f0 (+0xf0..+0x154) */
#define SM8750_PDC_SPI_CFG_PAGE_OFF  0xF0u
#define SM8750_PDC_SPI_CFG_SIZE      0x64u

#define SM8750_PDC_VERSION_REG       0x1000u
#define SM8750_PDC_MIN_VERSION       0x00030200u   /* PDC_VERSION_3_2 */
#define SM8750_PDC_IRQ_CFG_BASE      0x110u        /* pdc_v3_2.irq_cfg_reg */
#define SM8750_PDC_TYPE_MASK         0x7u
#define SM8750_PDC_LEVEL_HIGH        4u
#define SM8750_PDC_EDGE_RISING       6u
#define SM8750_PDC_EDGE_DUAL         7u
#define SM8750_PDC_IRQ_ENABLE        (1u << 3)     /* pdc_cfg_v3_2.irq_enable */
#define SM8750_PDC_GPIO_MASK         (1u << 4)     /* pdc_cfg_v3_2.gpio_irq_mask */
#define SM8750_PDC_GPIO_STS          (1u << 5)     /* pdc_cfg_v3_2.gpio_irq_sts */

#define SM8750_PDC_SPMI_PIN          1u            /* sm8750.dtsi spmi@c400000 <&pdc 1 IRQ_TYPE_LEVEL_HIGH> */
#define SM8750_PDC_SPMI_INTID        778u          /* qcom,pdc-ranges <0 745 51>: 745 + 1 + 32 = 778 */
#define SM8750_PDC_HALL_GPIO         97u           /* sm8750-erhai.dts switch-lid gpio97 */
#define SM8750_PDC_HALL_PIN          100u          /* pinctrl-sm8750.c { 97, 100 } */
#define SM8750_PDC_HALL_INTID        643u          /* qcom,pdc-ranges <98 609 32>: 609 + (100 - 98) + 32 = 643 */
#define SM8750_PDC_KBD_GPIO          96u
#define SM8750_PDC_KBD_PIN           129u          /* pinctrl-sm8750.c { 96, 129 } */

/* Hall switch contact bounce filter (drivers/input/keyboard/gpio_keys.c) */
#define ERHAI_HALL_DEBOUNCE_US      5000u

/* SM8750 TLMM GPIO INTR_CFG / INTR_STATUS (drivers/pinctrl/qcom/pinctrl-sm8750.c) */
#define SM8750_TLMM_INTR_CFG_OFF     0x08u
#define SM8750_TLMM_INTR_STS_OFF     0x0Cu
#define SM8750_TLMM_INTR_ENABLE      (1u << 0)
#define SM8750_TLMM_INTR_POL_HIGH    (1u << 1)
#define SM8750_TLMM_INTR_DET_SHIFT   2u
#define SM8750_TLMM_INTR_DET_MASK    (3u << 2)
#define SM8750_TLMM_INTR_DET_RISING  (1u << 2)
#define SM8750_TLMM_INTR_DET_FALLING (2u << 2)
#define SM8750_TLMM_INTR_RAW_STS     (1u << 4)
#define SM8750_TLMM_WAKEUP_PRESENT   (1u << 6)     /* pinctrl-sm8750.c intr_wakeup_present_bit */
#define SM8750_TLMM_WAKEUP_ENABLE    (1u << 7)     /* pinctrl-sm8750.c intr_wakeup_enable_bit */
#define SM8750_TLMM_TARGET_MASK      (7u << 8)
#define SM8750_TLMM_TARGET_KPSS      (3u << 8)     /* pinctrl-sm8750.c intr_target_kpss_val = 3 */

/* PMK8550 SPMI peripherals & PIC (pmk8550.dtsi + drivers/spmi/spmi-pmic-arb.c v7) */
#define SM8750_SPMI_INTR_PA          0x0C4C0000ULL /* sm8750.dtsi spmi@c400000 "intr" */
#define SM8750_SPMI_CHNLS_PA         0x0C500000ULL /* sm8750.dtsi spmi@c400000 "chnls" */
#define SM8750_SPMI_CHNL_STRIDE      0x1000u       /* spmi-pmic-arb.c pmic_arb_offset_v7 */
#define SM8750_SPMI_PIC_ACC_ENABLE   0x100u        /* pmic_arb_acc_enable_v7 */
#define SM8750_SPMI_PIC_IRQ_STATUS   0x104u        /* pmic_arb_irq_status_v7 */
#define SM8750_SPMI_PIC_IRQ_CLEAR    0x108u        /* pmic_arb_irq_clear_v7 */
#define SM8750_SPMI_PIC_ACC_EN_BIT   (1u << 0)     /* SPMI_PIC_ACC_ENABLE_BIT */
#define SM8750_SPMI_MAX_WORDS        32u           /* up to 1024 APIDs */

/* PMIC peripheral QPNPINT registers (drivers/spmi/spmi-pmic-arb.c enum qpnpint_regs) */
#define SM8750_QPNPINT_SET_TYPE      0x11u
#define SM8750_QPNPINT_POL_HIGH      0x12u
#define SM8750_QPNPINT_POL_LOW       0x13u
#define SM8750_QPNPINT_LATCHED_CLR   0x14u
#define SM8750_QPNPINT_EN_SET        0x15u
#define SM8750_QPNPINT_EN_CLR        0x16u

/* PMK8550 PON & RTC (pmk8550.dtsi + drivers/rtc/rtc-pm8xxx.c pmk8350_regs) */
#define SM8750_PPID_PON              0x013u        /* pmk8550_pon: pon@1300 */
#define SM8750_PON_PWRKEY_IRQ_BIT    (1u << 7)     /* pmk8550.dtsi pon_pwrkey interrupts <0x0 0x13 0x7> */
#define SM8750_PPID_RTC_READ         0x061u        /* pmk8550_rtc reg 0x6100 */
#define SM8750_RTC_READ_OFF          0x48u         /* pmk8350_regs.read & 0xff */
#define SM8750_PPID_RTC_ALARM        0x062u        /* pmk8550_rtc reg 0x6200 */
#define SM8750_RTC_ALARM_RW_OFF      0x40u         /* pmk8350_regs.alarm_rw & 0xff */
#define SM8750_RTC_ALARM_CTRL_OFF    0x46u         /* pmk8350_regs.alarm_ctrl & 0xff */
#define SM8750_RTC_ALARM_EN_BIT      (1u << 7)     /* pmk8350_regs.alarm_en */
#define SM8750_RTC_ALARM_CTRL2_OFF   0x48u         /* pmk8350_regs.alarm_ctrl2 & 0xff */
#define SM8750_RTC_ALARM_CLR_BIT     (1u << 0)     /* rtc-pm8xxx.c PM8xxx_RTC_ALARM_CLEAR */
#define SM8750_RTC_ALARM_IRQ_BIT     (1u << 1)     /* pmk8550.dtsi pmk8550_rtc interrupts <0x0 0x62 0x1> */

struct sm8750_pdc_range {
	uint32_t pin_base;
	uint32_t spi_base;
	uint32_t count;
};

/* sm8750.dtsi qcom,pdc-ranges -> GIC INTID (SPI + 32) */
static inline uint32_t
sm8750_pdc_pin_to_intid(uint32_t pin)
{
	static const struct sm8750_pdc_range ranges[] = {
		{ 0u,   745u, 51u },
		{ 51u,  527u, 47u },
		{ 98u,  609u, 32u },
		{ 130u, 717u, 12u },
		{ 142u, 251u,  5u },
		{ 147u, 796u, 16u },
	};
	for (uint32_t i = 0; i < (uint32_t)(sizeof(ranges) / sizeof(ranges[0])); i++) {
		if (pin >= ranges[i].pin_base && pin - ranges[i].pin_base < ranges[i].count) {
			return ranges[i].spi_base + (pin - ranges[i].pin_base) + 32u;
		}
	}
	return 0u;
}

static inline uint32_t
sm8750_tlmm_gpio_to_pdc_pin(uint32_t gpio)
{
	if (gpio == SM8750_PDC_HALL_GPIO) {
		return SM8750_PDC_HALL_PIN;
	}
	if (gpio == SM8750_PDC_KBD_GPIO) {
		return SM8750_PDC_KBD_PIN;
	}
	return 0u;
}

/* drivers/irqchip/qcom-pdc.c spi_configure_type: 0 = edge, 1 = level */
static inline bool
sm8750_pdc_spi_cfg_pos(uint32_t intid, uint32_t *word_off, uint32_t *bit_mask)
{
	if (intid < 32u) {
		return false;
	}
	const uint32_t spi = intid - 32u;
	const uint32_t off = (spi / 32u) * 4u;
	if (off >= SM8750_PDC_SPI_CFG_SIZE || SM8750_PDC_SPI_CFG_SIZE - off < 4u) {
		return false;
	}
	*word_off = SM8750_PDC_SPI_CFG_PAGE_OFF + off;
	*bit_mask = 1u << (spi % 32u);
	return true;
}

static inline uint32_t
sm8750_pdc_irq_cfg_arm(uint32_t cur, uint32_t type, bool is_gpio)
{
	uint32_t v = (cur & ~SM8750_PDC_TYPE_MASK) | (type & SM8750_PDC_TYPE_MASK);
	v |= SM8750_PDC_IRQ_ENABLE;
	if (is_gpio) {
		v &= ~(SM8750_PDC_GPIO_MASK | SM8750_PDC_GPIO_STS);
	}
	return v;
}

static inline uint32_t
sm8750_pdc_irq_cfg_disarm(uint32_t cur, bool is_gpio)
{
	uint32_t v = cur & ~SM8750_PDC_IRQ_ENABLE;
	if (is_gpio) {
		v |= SM8750_PDC_GPIO_MASK;
	}
	return v;
}

/*
 * Linux drivers/pinctrl/qcom/pinctrl-msm.c msm_gpio_irq_reqres & msm_gpio_irq_set_type:
 * set intr_wakeup_enable_bit (7) if and only if intr_wakeup_present_bit (6) is set.
 */
static inline uint32_t
sm8750_tlmm_intr_cfg_arm(uint32_t cur, bool rising)
{
	uint32_t v = cur;
	v |= SM8750_TLMM_INTR_RAW_STS;
	v &= ~(SM8750_TLMM_INTR_DET_MASK | SM8750_TLMM_INTR_POL_HIGH | SM8750_TLMM_TARGET_MASK);
	v |= rising ? SM8750_TLMM_INTR_DET_RISING : SM8750_TLMM_INTR_DET_FALLING;
	v |= SM8750_TLMM_INTR_POL_HIGH | SM8750_TLMM_TARGET_KPSS;
	if ((v & SM8750_TLMM_WAKEUP_PRESENT) != 0u) {
		v |= SM8750_TLMM_WAKEUP_ENABLE;
	}
	v &= ~SM8750_TLMM_INTR_ENABLE; /* PDC handles wake delivery while suspended */
	return v;
}

static inline uint32_t
sm8750_tlmm_intr_cfg_disarm(uint32_t cur)
{
	return cur & ~(SM8750_TLMM_WAKEUP_ENABLE | SM8750_TLMM_INTR_ENABLE);
}

static inline uint32_t
sm8750_rtc_le32(const uint8_t b[4])
{
	return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

/* Linux drivers/rtc/rtc-pm8xxx.c pm8xxx_rtc_read_raw: retry when LSB wraps between 4-byte read and LSB verify. */
static inline bool
sm8750_rtc_needs_retry(const uint8_t first_read[4], uint8_t verify_lsb)
{
	return verify_lsb < first_read[0];
}

/*
 * Linux drivers/spmi/spmi-pmic-arb.c pmic_arb_chained_irq:
 * match owned RTC alarm and PON APIDs in OWNER_ACC_STATUS without clearing or claiming foreign APIDs.
 */
static inline void
sm8750_spmi_dispatch_owned(const uint32_t *acc_words, uint32_t num_words,
    int rtc_apid, uint32_t rtc_irq_sts, int pon_apid, uint32_t pon_irq_sts,
    bool *rtc_hit, bool *pon_hit, bool *foreign_seen)
{
	*rtc_hit = false;
	*pon_hit = false;
	*foreign_seen = false;
	for (uint32_t w = 0; w < num_words; w++) {
		uint32_t bits = acc_words[w];
		while (bits != 0u) {
			uint32_t b = (uint32_t)__builtin_ctz(bits);
			bits &= ~(1u << b);
			int apid = (int)(w * 32u + b);
			if (rtc_apid >= 0 && apid == rtc_apid) {
				if ((rtc_irq_sts & SM8750_RTC_ALARM_IRQ_BIT) != 0u) {
					*rtc_hit = true;
				}
				if ((rtc_irq_sts & ~SM8750_RTC_ALARM_IRQ_BIT) != 0u) {
					*foreign_seen = true;
				}
			} else if (pon_apid >= 0 && apid == pon_apid) {
				if ((pon_irq_sts & SM8750_PON_PWRKEY_IRQ_BIT) != 0u) {
					*pon_hit = true;
				}
				if ((pon_irq_sts & ~SM8750_PON_PWRKEY_IRQ_BIT) != 0u) {
					*foreign_seen = true;
				}
			} else {
				*foreign_seen = true;
			}
		}
	}
}

#endif /* _ARM64_SM8750_PDC_H_ */
