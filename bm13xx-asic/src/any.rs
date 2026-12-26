//! A chip model for the chains whose chips are only known once they are enumerated.

/// ## Make a chip model that stands for any of a list of chips
///
/// The enum implements [`Asic`](crate::Asic). It starts as its first chip, and becomes the one a
/// chain identifies ([`Asic::identify`](crate::Asic::identify)): give its default value to the
/// enumeration of the chain, which then fails only if the chips are none of the list. Each chip
/// is made by its `Default`, or by the expression after `=`.
///
/// ### Example
/// ```ignore
/// bm13xx_asic::any_asic! {
///     /// The chips this program runs.
///     pub enum AnyAsic {
///         Bm1368(BM1368),
///         Bm1370(BM1370) = BM1370::new_with_board(BoardConfig::S21_PRO),
///     }
/// }
///
/// let chain = Chain::enumerate(AnyAsic::default(), uart, busy, reset, delay).await?;
/// match chain.asic() {
///     AnyAsic::Bm1368(_) => { /* … */ }
///     AnyAsic::Bm1370(_) => { /* … */ }
/// }
/// ```
#[macro_export]
macro_rules! any_asic {
    (
        $(#[$meta:meta])*
        $vis:vis enum $name:ident {
            $($(#[$variant_meta:meta])* $variant:ident($asic:ty) $(= $new:expr)?),+ $(,)?
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone)]
        #[allow(clippy::large_enum_variant)]
        $vis enum $name {
            $($(#[$variant_meta])* $variant($asic),)+
        }

        impl $name {
            /// The chip that identifies with `chip_id`, `None` if it is not in the list.
            $vis fn from_chip_id(chip_id: u16) -> Option<Self> {
                $(
                    let asic: $asic = $crate::any_asic!(@new $($new)?);
                    if $crate::Asic::chip_id_matches(&asic, chip_id) {
                        return Some(Self::$variant(asic));
                    }
                )+
                None
            }
        }

        impl Default for $name {
            fn default() -> Self {
                $crate::any_asic!(@first $($variant $(= $new)?,)+)
            }
        }

        impl $crate::Asic for $name {
            fn identify(&mut self, chip_id: u16) -> bool {
                if !self.chip_id_matches(chip_id) {
                    let Some(asic) = Self::from_chip_id(chip_id) else {
                        return false;
                    };
                    *self = asic;
                }
                true
            }
            fn sequence_mut(&mut self) -> &mut $crate::SequenceStep {
                match self {
                    $(Self::$variant(asic) => asic.sequence_mut(),)+
                }
            }
            fn reset(&mut self) {
                match self {
                    $(Self::$variant(asic) => asic.reset(),)+
                }
            }
            fn chip_id(&self) -> u16 {
                match self {
                    $(Self::$variant(asic) => asic.chip_id(),)+
                }
            }
            fn chip_id_matches(&self, chip_id: u16) -> bool {
                match self {
                    $(Self::$variant(asic) => asic.chip_id_matches(chip_id),)+
                }
            }
            fn max_addr_interval(&self) -> usize {
                match self {
                    $(Self::$variant(asic) => asic.max_addr_interval(),)+
                }
            }
            fn core_reset_at_enumeration(&self) -> bool {
                match self {
                    $(Self::$variant(asic) => asic.core_reset_at_enumeration(),)+
                }
            }
            fn core_count(&self) -> usize {
                match self {
                    $(Self::$variant(asic) => asic.core_count(),)+
                }
            }
            fn core_small_core_count(&self) -> usize {
                match self {
                    $(Self::$variant(asic) => asic.core_small_core_count(),)+
                }
            }
            fn small_core_count(&self) -> usize {
                match self {
                    $(Self::$variant(asic) => asic.small_core_count(),)+
                }
            }
            fn short_cores(&self) -> &'static [(usize, usize)] {
                match self {
                    $(Self::$variant(asic) => asic.short_cores(),)+
                }
            }
            fn small_cores_of(&self, core: usize) -> usize {
                match self {
                    $(Self::$variant(asic) => asic.small_cores_of(core),)+
                }
            }
            fn cno_interval(&self) -> usize {
                match self {
                    $(Self::$variant(asic) => asic.cno_interval(),)+
                }
            }
            fn cno_bits(&self) -> u32 {
                match self {
                    $(Self::$variant(asic) => asic.cno_bits(),)+
                }
            }
            fn hash_freq(&self) -> $crate::__private::HertzU64 {
                match self {
                    $(Self::$variant(asic) => asic.hash_freq(),)+
                }
            }
            fn input_clock_freq(&self) -> $crate::__private::HertzU64 {
                match self {
                    $(Self::$variant(asic) => asic.input_clock_freq(),)+
                }
            }
            fn init_next(&mut self, difficulty: u32) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.init_next(difficulty),)+
                }
            }
            fn set_baudrate_next(&mut self, baudrate: u32, chain_domain_cnt: usize, domain_asic_cnt: usize, asic_addr_interval: usize) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.set_baudrate_next(baudrate, chain_domain_cnt, domain_asic_cnt, asic_addr_interval),)+
                }
            }
            fn reset_core_next(&mut self, dest: $crate::__private::Destination) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.reset_core_next(dest),)+
                }
            }
            fn set_hash_freq_next(&mut self, target_freq: $crate::__private::HertzU64) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.set_hash_freq_next(target_freq),)+
                }
            }
            fn set_chip_hash_freq_next(&mut self, dest: $crate::__private::Destination, freq: $crate::__private::HertzU64) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.set_chip_hash_freq_next(dest, freq),)+
                }
            }
            fn nonce_chip_index(&self, nonce: u32, version_rolling: bool, chain_asic_num: usize, asic_addr_interval: usize) -> Option<usize> {
                match self {
                    $(Self::$variant(asic) => asic.nonce_chip_index(nonce, version_rolling, chain_asic_num, asic_addr_interval),)+
                }
            }
            fn split_nonce_between_chips_next(&mut self, chain_asic_num: usize, asic_addr_interval: usize) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.split_nonce_between_chips_next(chain_asic_num, asic_addr_interval),)+
                }
            }
            fn set_version_rolling_next(&mut self, mask: u32, chain_asic_num: usize, asic_addr_interval: usize) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.set_version_rolling_next(mask, chain_asic_num, asic_addr_interval),)+
                }
            }
            fn set_hash_counting_next(&mut self, hash_freq: $crate::__private::HertzU64, chain_asic_num: usize, asic_addr_interval: usize) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.set_hash_counting_next(hash_freq, chain_asic_num, asic_addr_interval),)+
                }
            }
            fn hash_counter_reg(&self) -> Option<u8> {
                match self {
                    $(Self::$variant(asic) => asic.hash_counter_reg(),)+
                }
            }
            fn hash_domain_counter_regs(&self) -> &'static [u8] {
                match self {
                    $(Self::$variant(asic) => asic.hash_domain_counter_regs(),)+
                }
            }
            fn core_read_gate(&self) -> Option<(u8, u32)> {
                match self {
                    $(Self::$variant(asic) => asic.core_read_gate(),)+
                }
            }
            fn core_hash_domain(&self, core: usize) -> Option<usize> {
                match self {
                    $(Self::$variant(asic) => asic.core_hash_domain(core),)+
                }
            }
            fn nonce_core(&self, nonce: u32) -> Option<usize> {
                match self {
                    $(Self::$variant(asic) => asic.nonce_core(nonce),)+
                }
            }
            fn core_hash_clock_freq(&self, count: u16) -> Option<$crate::__private::HertzU64> {
                match self {
                    $(Self::$variant(asic) => asic.core_hash_clock_freq(count),)+
                }
            }
            fn die_temp_next(&mut self, dest: $crate::__private::Destination) -> Option<$crate::SensorStep> {
                match self {
                    $(Self::$variant(asic) => asic.die_temp_next(dest),)+
                }
            }
            fn die_temp_celsius(&self, samples: &[u32]) -> Option<f32> {
                match self {
                    $(Self::$variant(asic) => asic.die_temp_celsius(samples),)+
                }
            }
            fn i2c_master_enable_next(&mut self, dest: $crate::__private::Destination) -> Option<$crate::CmdDelay> {
                match self {
                    $(Self::$variant(asic) => asic.i2c_master_enable_next(dest),)+
                }
            }
            fn supply_voltage_next(&mut self, dest: $crate::__private::Destination, channel: u8) -> Option<$crate::SensorStep> {
                match self {
                    $(Self::$variant(asic) => asic.supply_voltage_next(dest, channel),)+
                }
            }
            fn supply_voltage_mv(&self, channel: u8, samples: &[u32]) -> Option<f32> {
                match self {
                    $(Self::$variant(asic) => asic.supply_voltage_mv(channel, samples),)+
                }
            }
        }
    };
    (@new) => {
        Default::default()
    };
    (@new $new:expr) => {
        $new
    };
    (@first $variant:ident $(= $new:expr)?, $($rest:tt)*) => {
        Self::$variant($crate::any_asic!(@new $($new)?))
    };
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::{collections::BTreeSet, string::String, vec::Vec};

    /// The names of the functions of `source`.
    fn functions(source: &str) -> BTreeSet<String> {
        let mut words = source.split_whitespace();
        let mut names = Vec::new();
        while let Some(word) = words.next() {
            if word == "fn" {
                let name = words.next().unwrap().split('(').next().unwrap();
                names.push(name.into());
            }
        }
        names.into_iter().collect()
    }

    /// A method left to its default would hide that of the chip.
    #[test]
    fn every_method_goes_to_the_chip() {
        let asic = include_str!("lib.rs");
        let asic = functions(&asic[asic.find("pub trait Asic {").unwrap()..]);
        let any = include_str!("any.rs");
        let start = any.find("impl $crate::Asic for $name").unwrap();
        let any = functions(&any[start..any.find("(@new) =>").unwrap()]);
        assert!(asic.len() > 30);
        assert_eq!(asic, any);
    }
}
