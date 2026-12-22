//! Elonics E4000 tuner.
//!
//! A port of librtlsdr's `tuner_e4k.c` (GPL-2.0-or-later, Harald Welte,
//! Sylvain Munaut and Hoernchen), with the gain choice of its `e4000_set_gain`
//! in `librtlsdr.c`. Every register, table and step below is that file's.

use crate::error::{Error, Result};
use crate::transport::I2cBus;

pub const I2C_ADDR: u8 = 0xc8;
pub const CHECK_ADDR: u8 = 0x02;
pub const CHECK_VAL: u8 = 0x40;

const MASTER1: u8 = 0x00;
const CLK_INP: u8 = 0x05;
const REF_CLK: u8 = 0x06;
const SYNTH1: u8 = 0x07;
const SYNTH3: u8 = 0x09;
const SYNTH4: u8 = 0x0a;
const SYNTH5: u8 = 0x0b;
const SYNTH7: u8 = 0x0d;
const FILT1: u8 = 0x10;
const FILT2: u8 = 0x11;
const FILT3: u8 = 0x12;
const GAIN1: u8 = 0x14;
const GAIN2: u8 = 0x15;
const GAIN3: u8 = 0x16;
const GAIN4: u8 = 0x17;
const AGC1: u8 = 0x1a;
const AGC4: u8 = 0x1d;
const AGC5: u8 = 0x1e;
const AGC6: u8 = 0x1f;
const AGC7: u8 = 0x20;
const AGC11: u8 = 0x24;
const DC5: u8 = 0x2d;
const DCTIME1: u8 = 0x70;
const DCTIME2: u8 = 0x71;
const BIAS: u8 = 0x78;
const CLKOUT_PWDN: u8 = 0x7a;

const MASTER1_RESET: u8 = 1 << 0;
const MASTER1_NORM_STBY: u8 = 1 << 1;
const MASTER1_POR_DET: u8 = 1 << 2;
const SYNTH1_PLL_LOCK: u8 = 1 << 0;
const FILT3_DISABLE: u8 = 1 << 5;
const AGC1_MOD_MASK: u8 = 0xf;
const AGC_MOD_SERIAL: u8 = 0x0;
const AGC_MOD_IF_SERIAL_LNA_AUTON: u8 = 0x9;
const AGC7_MIX_GAIN_AUTO: u8 = 1 << 0;
const CLKOUT_DISABLE: u8 = 0x96;

const PLL_Y: u64 = 65536;
const FOSC_MIN: u32 = 16_000_000;
const FOSC_MAX: u32 = 30_000_000;

const PLL_VARS: [(u32, u8, u32); 10] = [
    (72_400_000, (1 << 3) | 7, 48),
    (81_200_000, (1 << 3) | 6, 40),
    (108_300_000, (1 << 3) | 5, 32),
    (162_500_000, (1 << 3) | 4, 24),
    (216_600_000, (1 << 3) | 3, 16),
    (325_000_000, (1 << 3) | 2, 12),
    (350_000_000, (1 << 3) | 1, 8),
    (432_000_000, 3, 8),
    (667_000_000, 2, 6),
    (1_200_000_000, 1, 4),
];

const RF_FILTER_UHF: [u32; 16] = [
    360_000_000,
    380_000_000,
    405_000_000,
    425_000_000,
    450_000_000,
    475_000_000,
    505_000_000,
    540_000_000,
    575_000_000,
    615_000_000,
    670_000_000,
    720_000_000,
    760_000_000,
    840_000_000,
    890_000_000,
    970_000_000,
];

const RF_FILTER_L: [u32; 16] = [
    1_300_000_000,
    1_320_000_000,
    1_360_000_000,
    1_410_000_000,
    1_445_000_000,
    1_460_000_000,
    1_490_000_000,
    1_530_000_000,
    1_560_000_000,
    1_590_000_000,
    1_640_000_000,
    1_660_000_000,
    1_680_000_000,
    1_700_000_000,
    1_720_000_000,
    1_750_000_000,
];

const MIX_FILTER_BW: [u32; 16] = [
    27_000_000, 27_000_000, 27_000_000, 27_000_000, 27_000_000, 27_000_000, 27_000_000, 27_000_000,
    4_600_000, 4_200_000, 3_800_000, 3_400_000, 3_300_000, 2_700_000, 2_300_000, 1_900_000,
];

const IFRC_FILTER_BW: [u32; 16] = [
    21_400_000, 21_000_000, 17_600_000, 14_700_000, 12_400_000, 10_600_000, 9_000_000, 7_700_000,
    6_400_000, 5_300_000, 4_400_000, 3_400_000, 2_600_000, 1_800_000, 1_200_000, 1_000_000,
];

const IFCH_FILTER_BW: [u32; 32] = [
    5_500_000, 5_300_000, 5_000_000, 4_800_000, 4_600_000, 4_400_000, 4_300_000, 4_100_000,
    3_900_000, 3_800_000, 3_700_000, 3_600_000, 3_400_000, 3_300_000, 3_200_000, 3_100_000,
    3_000_000, 2_950_000, 2_900_000, 2_800_000, 2_750_000, 2_700_000, 2_600_000, 2_550_000,
    2_500_000, 2_450_000, 2_400_000, 2_300_000, 2_280_000, 2_240_000, 2_200_000, 2_150_000,
];

const LNA_GAINS: [(i32, u8); 13] = [
    (-50, 0),
    (-25, 1),
    (0, 4),
    (25, 5),
    (50, 6),
    (75, 7),
    (100, 8),
    (125, 9),
    (150, 10),
    (175, 11),
    (200, 12),
    (250, 13),
    (300, 14),
];

const LNA_GAIN_MAX_TENTHS: i32 = 300;
const MIXER_LOW_DB: i32 = 4;
const MIXER_HIGH_DB: i32 = 12;
const MIXER_HIGH_ABOVE_TENTHS: i32 = 340;

const IF_STAGE1_DB: [i8; 2] = [-3, 6];
const IF_STAGE23_DB: [i8; 4] = [0, 3, 6, 9];
const IF_STAGE4_DB: [i8; 4] = [0, 1, 2, 2];
const IF_STAGE56_DB: [i8; 8] = [3, 6, 9, 12, 15, 15, 15, 15];

#[derive(Clone, Copy)]
struct Field {
    reg: u8,
    shift: u8,
    width: u8,
}

impl Field {
    fn mask(self) -> u8 {
        (((1u16 << self.width) - 1) as u8) << self.shift
    }
}

const IF_STAGE_FIELDS: [Field; 6] = [
    Field { reg: GAIN3, shift: 0, width: 1 },
    Field { reg: GAIN3, shift: 1, width: 2 },
    Field { reg: GAIN3, shift: 3, width: 2 },
    Field { reg: GAIN3, shift: 5, width: 2 },
    Field { reg: GAIN4, shift: 0, width: 3 },
    Field { reg: GAIN4, shift: 3, width: 3 },
];

const MIX_FIELD: Field = Field { reg: FILT2, shift: 4, width: 4 };
const CHAN_FIELD: Field = Field { reg: FILT3, shift: 0, width: 5 };
const RC_FIELD: Field = Field { reg: FILT2, shift: 0, width: 4 };

const DEFAULT_IF_GAINS_DB: [i8; 6] = [6, 0, 0, 0, 9, 9];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Band {
    Vhf2,
    Vhf3,
    Uhf,
    L,
}

impl Band {
    fn of(flo: u32) -> Self {
        if flo < 140_000_000 {
            Self::Vhf2
        } else if flo < 350_000_000 {
            Self::Vhf3
        } else if flo < 1_135_000_000 {
            Self::Uhf
        } else {
            Self::L
        }
    }

    fn bits(self) -> u8 {
        match self {
            Self::Vhf2 => 0,
            Self::Vhf3 => 1,
            Self::Uhf => 2,
            Self::L => 3,
        }
    }

    fn bias(self) -> u8 {
        match self {
            Self::L => 0,
            Self::Vhf2 | Self::Vhf3 | Self::Uhf => 3,
        }
    }

    fn rf_filter(self, flo: u32) -> u8 {
        match self {
            Self::Vhf2 | Self::Vhf3 => 0,
            Self::Uhf => closest(&RF_FILTER_UHF, flo) as u8,
            Self::L => closest(&RF_FILTER_L, flo) as u8,
        }
    }
}

fn closest(table: &[u32], freq: u32) -> usize {
    let mut best = 0;
    let mut best_delta = u32::MAX;
    for (i, v) in table.iter().enumerate() {
        let delta = freq.abs_diff(*v);
        if delta < best_delta {
            best_delta = delta;
            best = i;
        }
    }
    best
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PllParams {
    pub synth7: u8,
    pub z: u8,
    pub x: u16,
    pub flo: u32,
}

pub fn compute_pll(fosc: u32, intended_flo: u32) -> Result<PllParams> {
    if !(FOSC_MIN..=FOSC_MAX).contains(&fosc) {
        return Err(Error::Tuner(format!(
            "E4000 reference of {fosc} Hz is outside {FOSC_MIN} to {FOSC_MAX} Hz"
        )));
    }
    let (synth7, r) = PLL_VARS
        .iter()
        .find(|(freq, _, _)| intended_flo < *freq)
        .map(|(_, s, m)| (*s, *m as u64))
        .unwrap_or((0, 2));
    let fosc64 = fosc as u64;
    let fvco = intended_flo as u64 * r;
    let z = fvco / fosc64;
    if z > 255 {
        return Err(Error::Tuner(format!(
            "E4000 cannot reach {intended_flo} Hz: multiplier {z} is above 255"
        )));
    }
    let remainder = fvco - fosc64 * z;
    let x = remainder * PLL_Y / fosc64;
    let flo = ((fosc64 * z + fosc64 * x / PLL_Y) / r) as u32;
    Ok(PllParams { synth7, z: z as u8, x: x as u16, flo })
}

pub fn offset_tuning_if(rate: u32) -> u32 {
    (rate / 2) * 170 / 100
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IfStage {
    pub number: u8,
    pub default_tenths: i32,
    pub tenths: &'static [i32],
}

const fn db_to_tenths<const N: usize>(db: [i8; N]) -> [i32; N] {
    let mut out = [0i32; N];
    let mut i = 0;
    while i < N {
        out[i] = db[i] as i32 * 10;
        i += 1;
    }
    out
}

const IF_STAGE1_TENTHS: [i32; 2] = db_to_tenths(IF_STAGE1_DB);
const IF_STAGE23_TENTHS: [i32; 4] = db_to_tenths(IF_STAGE23_DB);
const IF_STAGE4_TENTHS: [i32; 3] = [0, 10, 20];
const IF_STAGE56_TENTHS: [i32; 5] = [30, 60, 90, 120, 150];

pub const IF_STAGES: [IfStage; 6] = [
    IfStage { number: 1, default_tenths: 60, tenths: &IF_STAGE1_TENTHS },
    IfStage { number: 2, default_tenths: 0, tenths: &IF_STAGE23_TENTHS },
    IfStage { number: 3, default_tenths: 0, tenths: &IF_STAGE23_TENTHS },
    IfStage { number: 4, default_tenths: 0, tenths: &IF_STAGE4_TENTHS },
    IfStage { number: 5, default_tenths: 90, tenths: &IF_STAGE56_TENTHS },
    IfStage { number: 6, default_tenths: 90, tenths: &IF_STAGE56_TENTHS },
];

fn stage_table(stage: u8) -> Option<&'static [i8]> {
    match stage {
        1 => Some(&IF_STAGE1_DB),
        2 | 3 => Some(&IF_STAGE23_DB),
        4 => Some(&IF_STAGE4_DB),
        5 | 6 => Some(&IF_STAGE56_DB),
        _ => None,
    }
}

pub struct E4k {
    fosc: u32,
    band: Band,
    flo: u32,
}

impl E4k {
    pub fn new(fosc: u32) -> Self {
        Self { fosc, band: Band::Vhf2, flo: 0 }
    }

    pub fn set_xtal(&mut self, fosc: u32) {
        self.fosc = fosc;
    }

    #[cfg(test)]
    pub fn tuned(&self) -> u32 {
        self.flo
    }

    fn read<B: I2cBus>(&self, bus: &B, reg: u8) -> Result<u8> {
        bus.i2c_write(I2C_ADDR, &[reg])?;
        bus.i2c_read(I2C_ADDR, 1)?
            .first()
            .copied()
            .ok_or_else(|| Error::Tuner(format!("E4000 register {reg:#04x} gave no data")))
    }

    fn write<B: I2cBus>(&self, bus: &B, reg: u8, val: u8) -> Result<()> {
        bus.i2c_write(I2C_ADDR, &[reg, val])
    }

    fn set_mask<B: I2cBus>(&self, bus: &B, reg: u8, mask: u8, val: u8) -> Result<()> {
        let tmp = self.read(bus, reg)?;
        if tmp & mask == val {
            return Ok(());
        }
        self.write(bus, reg, (tmp & !mask) | (val & mask))
    }

    fn set_field<B: I2cBus>(&self, bus: &B, field: Field, val: u8) -> Result<()> {
        self.set_mask(bus, field.reg, field.mask(), val << field.shift)
    }

    pub fn init<B: I2cBus>(&mut self, bus: &B) -> Result<()> {
        let _ = self.read(bus, 0);
        self.write(bus, MASTER1, MASTER1_RESET | MASTER1_NORM_STBY | MASTER1_POR_DET)?;
        self.write(bus, CLK_INP, 0x00)?;
        self.write(bus, REF_CLK, 0x00)?;
        self.write(bus, CLKOUT_PWDN, CLKOUT_DISABLE)?;

        for (reg, val) in [
            (0x7e, 0x01),
            (0x7f, 0xfe),
            (0x82, 0x00),
            (0x86, 0x50),
            (0x87, 0x20),
            (0x88, 0x01),
            (0x9f, 0x7f),
            (0xa0, 0x07),
        ] {
            self.write(bus, reg, val)?;
        }

        self.write(bus, AGC4, 0x10)?;
        self.write(bus, AGC5, 0x04)?;
        self.write(bus, AGC6, 0x1a)?;
        self.enable_manual_gain(bus, true)?;
        self.enable_manual_gain(bus, false)?;

        for (i, db) in DEFAULT_IF_GAINS_DB.iter().enumerate() {
            self.set_if_gain(bus, i as u8 + 1, *db as i32 * 10)?;
        }

        self.set_if_filter(bus, MIX_FIELD, &MIX_FILTER_BW, 1_900_000)?;
        self.set_if_filter(bus, RC_FIELD, &IFRC_FILTER_BW, 1_000_000)?;
        self.set_if_filter(bus, CHAN_FIELD, &IFCH_FILTER_BW, 2_150_000)?;
        self.set_mask(bus, FILT3, FILT3_DISABLE, 0)?;

        self.set_mask(bus, DC5, 0x03, 0)?;
        self.set_mask(bus, DCTIME1, 0x03, 0)?;
        self.set_mask(bus, DCTIME2, 0x03, 0)
    }

    pub fn standby<B: I2cBus>(&self, bus: &B) -> Result<()> {
        self.set_mask(bus, MASTER1, MASTER1_NORM_STBY, 0)
    }

    fn set_if_filter<B: I2cBus>(
        &self,
        bus: &B,
        field: Field,
        table: &[u32],
        bw: u32,
    ) -> Result<()> {
        self.set_field(bus, field, closest(table, bw) as u8)
    }

    pub fn set_bandwidth<B: I2cBus>(&self, bus: &B, bw: u32) -> Result<()> {
        self.set_if_filter(bus, MIX_FIELD, &MIX_FILTER_BW, bw)?;
        self.set_if_filter(bus, RC_FIELD, &IFRC_FILTER_BW, bw)?;
        self.set_if_filter(bus, CHAN_FIELD, &IFCH_FILTER_BW, bw)
    }

    pub fn set_freq<B: I2cBus>(&mut self, bus: &B, freq: u32) -> Result<()> {
        let p = compute_pll(self.fosc, freq)?;
        self.write(bus, SYNTH7, p.synth7)?;
        self.write(bus, SYNTH3, p.z)?;
        self.write(bus, SYNTH4, (p.x & 0xff) as u8)?;
        self.write(bus, SYNTH5, (p.x >> 8) as u8)?;
        self.flo = p.flo;

        let band = Band::of(p.flo);
        self.write(bus, BIAS, band.bias())?;
        self.set_mask(bus, SYNTH1, 0x06, 0)?;
        self.set_mask(bus, SYNTH1, 0x06, band.bits() << 1)?;
        self.band = band;
        self.set_mask(bus, FILT1, 0xf, band.rf_filter(p.flo))?;

        if self.read(bus, SYNTH1)? & SYNTH1_PLL_LOCK == 0 {
            return Err(Error::Tuner(format!("E4000 PLL did not lock at {freq} Hz")));
        }
        Ok(())
    }

    pub fn enable_manual_gain<B: I2cBus>(&self, bus: &B, manual: bool) -> Result<()> {
        if manual {
            self.set_mask(bus, AGC1, AGC1_MOD_MASK, AGC_MOD_SERIAL)?;
            self.set_mask(bus, AGC7, AGC7_MIX_GAIN_AUTO, 0)
        } else {
            self.set_mask(bus, AGC1, AGC1_MOD_MASK, AGC_MOD_IF_SERIAL_LNA_AUTON)?;
            self.set_mask(bus, AGC7, AGC7_MIX_GAIN_AUTO, AGC7_MIX_GAIN_AUTO)?;
            self.set_mask(bus, AGC11, 0x7, 0)
        }
    }

    pub fn set_gain<B: I2cBus>(&self, bus: &B, tenths: i32) -> Result<()> {
        let mixer_db = if tenths > MIXER_HIGH_ABOVE_TENTHS { MIXER_HIGH_DB } else { MIXER_LOW_DB };
        let lna = LNA_GAIN_MAX_TENTHS.min(tenths - mixer_db * 10);
        let code = LNA_GAINS.iter().find(|(t, _)| *t == lna).map(|(_, c)| *c).ok_or_else(|| {
            Error::Tuner(format!("E4000 has no LNA step at {lna} tenths of a dB"))
        })?;
        self.set_mask(bus, GAIN1, 0xf, code)?;
        self.set_mask(bus, GAIN2, 1, u8::from(mixer_db == MIXER_HIGH_DB))
    }

    pub fn set_if_gain<B: I2cBus>(&self, bus: &B, stage: u8, tenths: i32) -> Result<()> {
        let table = stage_table(stage)
            .ok_or_else(|| Error::Tuner(format!("E4000 has no IF stage {stage}")))?;
        let idx = table.iter().position(|db| *db as i32 * 10 == tenths).ok_or_else(|| {
            Error::Tuner(format!("E4000 IF stage {stage} has no step at {tenths} tenths of a dB"))
        })?;
        self.set_field(bus, IF_STAGE_FIELDS[stage as usize - 1], idx as u8)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;

    struct Fake {
        regs: RefCell<[u8; 256]>,
        pointer: RefCell<u8>,
        writes: RefCell<Vec<(u8, u8)>>,
    }

    impl Fake {
        fn locked() -> Self {
            let mut regs = [0u8; 256];
            regs[SYNTH1 as usize] = SYNTH1_PLL_LOCK;
            Self {
                regs: RefCell::new(regs),
                pointer: RefCell::new(0),
                writes: RefCell::new(Vec::new()),
            }
        }

        fn take(&self) -> Vec<(u8, u8)> {
            std::mem::take(&mut *self.writes.borrow_mut())
        }
    }

    impl I2cBus for Fake {
        fn i2c_write(&self, addr: u8, data: &[u8]) -> Result<()> {
            assert_eq!(addr, I2C_ADDR);
            match data {
                [reg] => *self.pointer.borrow_mut() = *reg,
                [reg, val] => {
                    self.regs.borrow_mut()[*reg as usize] = *val;
                    self.writes.borrow_mut().push((*reg, *val));
                }
                other => panic!("unexpected write of {} bytes", other.len()),
            }
            Ok(())
        }

        fn i2c_read(&self, addr: u8, len: u16) -> Result<Vec<u8>> {
            assert_eq!(addr, I2C_ADDR);
            assert_eq!(len, 1);
            Ok(vec![self.regs.borrow()[*self.pointer.borrow() as usize]])
        }
    }

    const FOSC: u32 = 28_800_000;

    #[test]
    fn init_emits_the_reference_sequence_from_cleared_registers() {
        let bus = Fake::locked();
        E4k::new(FOSC).init(&bus).unwrap();
        assert_eq!(
            bus.take(),
            vec![
                (0x00, 0x07),
                (0x05, 0x00),
                (0x06, 0x00),
                (0x7a, 0x96),
                (0x7e, 0x01),
                (0x7f, 0xfe),
                (0x82, 0x00),
                (0x86, 0x50),
                (0x87, 0x20),
                (0x88, 0x01),
                (0x9f, 0x7f),
                (0xa0, 0x07),
                (0x1d, 0x10),
                (0x1e, 0x04),
                (0x1f, 0x1a),
                (0x1a, 0x09),
                (0x20, 0x01),
                (0x16, 0x01),
                (0x17, 0x02),
                (0x17, 0x12),
                (0x11, 0xf0),
                (0x11, 0xff),
                (0x12, 0x1f),
            ],
            "librtlsdr tuner_e4k.c e4k_init from a zeroed register file"
        );
    }

    #[test]
    fn tuning_100_mhz_programs_vhf2_with_r32_z111_x7281() {
        let bus = Fake::locked();
        let mut e = E4k::new(FOSC);
        e.set_freq(&bus, 100_000_000).unwrap();
        assert_eq!(
            bus.take(),
            vec![(0x0d, 0x0d), (0x09, 111), (0x0a, 0x71), (0x0b, 0x1c), (0x78, 3)],
            "librtlsdr e4k_compute_pll_params and e4k_tune_params at 100 MHz, 28.8 MHz reference"
        );
        assert_eq!(e.tuned(), 99_999_989);
    }

    #[test]
    fn tuning_433_92_mhz_programs_uhf_and_filter_three() {
        let bus = Fake::locked();
        let mut e = E4k::new(FOSC);
        e.set_freq(&bus, 433_920_000).unwrap();
        assert_eq!(
            bus.take(),
            vec![
                (0x0d, 0x02),
                (0x09, 90),
                (0x0a, 0x66),
                (0x0b, 0x66),
                (0x78, 3),
                (0x07, 0x05),
                (0x10, 0x03),
            ],
            "librtlsdr e4k_tune_params at 433.92 MHz, 28.8 MHz reference"
        );
        assert_eq!(e.tuned(), 433_919_970);
    }

    #[test]
    fn tuning_1500_mhz_programs_the_l_band_with_no_bias() {
        let bus = Fake::locked();
        let mut e = E4k::new(FOSC);
        e.set_freq(&bus, 1_500_000_000).unwrap();
        assert_eq!(
            bus.take(),
            vec![
                (0x0d, 0x00),
                (0x09, 104),
                (0x0a, 0xaa),
                (0x0b, 0x2a),
                (0x78, 0),
                (0x07, 0x07),
                (0x10, 0x06),
            ],
            "librtlsdr e4k_tune_params at 1.5 GHz, 28.8 MHz reference"
        );
    }

    #[test]
    fn an_unlocked_pll_is_an_error() {
        let bus = Fake::locked();
        bus.regs.borrow_mut()[SYNTH1 as usize] = 0;
        let r = E4k::new(FOSC).set_freq(&bus, 433_920_000);
        assert!(matches!(r, Err(Error::Tuner(m)) if m.contains("did not lock")));
    }

    #[test]
    fn a_reference_outside_16_to_30_mhz_is_refused() {
        assert!(compute_pll(15_999_999, 100_000_000).is_err());
        assert!(compute_pll(30_000_001, 100_000_000).is_err());
        assert!(compute_pll(16_000_000, 100_000_000).is_ok());
    }

    #[test]
    fn bandwidth_picks_the_closest_filter_step_in_each_filter() {
        let bus = Fake::locked();
        E4k::new(FOSC).set_bandwidth(&bus, 2_048_000).unwrap();
        assert_eq!(
            bus.take(),
            vec![(0x11, 0xf0), (0x11, 0xfd), (0x12, 0x1f)],
            "mixer 1.9 MHz, RC 1.8 MHz, channel 2.15 MHz are nearest 2.048 MHz"
        );
    }

    #[test]
    fn the_highest_gain_is_mixer_12_with_the_lna_at_30_db() {
        let bus = Fake::locked();
        let e = E4k::new(FOSC);
        e.enable_manual_gain(&bus, true).unwrap();
        e.set_gain(&bus, 420).unwrap();
        assert_eq!(bus.take(), vec![(0x14, 0x0e), (0x15, 0x01)]);
    }

    #[test]
    fn automatic_gain_selects_the_serial_lna_auto_mode_and_auto_mixer() {
        let bus = Fake::locked();
        E4k::new(FOSC).enable_manual_gain(&bus, false).unwrap();
        assert_eq!(bus.take(), vec![(0x1a, 0x09), (0x20, 0x01)]);
    }

    #[test]
    fn every_published_gain_has_an_lna_step() {
        for tenths in crate::gains::E4K {
            let bus = Fake::locked();
            E4k::new(FOSC).set_gain(&bus, *tenths).unwrap_or_else(|e| panic!("{tenths}: {e}"));
        }
        let bus = Fake::locked();
        assert!(E4k::new(FOSC).set_gain(&bus, 100).is_err());
    }

    #[test]
    fn if_stage_steps_write_their_index_into_their_field() {
        let bus = Fake::locked();
        let e = E4k::new(FOSC);
        e.set_if_gain(&bus, 1, 60).unwrap();
        e.set_if_gain(&bus, 3, 90).unwrap();
        e.set_if_gain(&bus, 4, 20).unwrap();
        e.set_if_gain(&bus, 6, 150).unwrap();
        assert_eq!(bus.take(), vec![(0x16, 0x01), (0x16, 0x19), (0x16, 0x59), (0x17, 0x20)]);
        assert!(e.set_if_gain(&bus, 1, 0).is_err());
        assert!(e.set_if_gain(&bus, 7, 0).is_err());
    }

    #[test]
    fn the_stage_lists_offered_to_a_panel_are_the_distinct_tuner_steps() {
        let counts: Vec<usize> = IF_STAGES.iter().map(|s| s.tenths.len()).collect();
        assert_eq!(counts, vec![2, 4, 4, 3, 5, 5]);
        for s in IF_STAGES {
            let bus = Fake::locked();
            for t in s.tenths {
                E4k::new(FOSC).set_if_gain(&bus, s.number, *t).unwrap();
            }
        }
    }

    #[test]
    fn offset_tuning_moves_the_oscillator_by_1_7_times_half_the_rate() {
        assert_eq!(offset_tuning_if(2_048_000), 1_740_800);
    }

    #[test]
    fn standby_clears_the_normal_mode_bit() {
        let bus = Fake::locked();
        bus.regs.borrow_mut()[MASTER1 as usize] = 0x07;
        E4k::new(FOSC).standby(&bus).unwrap();
        assert_eq!(bus.take(), vec![(0x00, 0x05)]);
    }
}
