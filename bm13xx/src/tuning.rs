//! Finding the fastest clock each chip can hold.
//!
//! Nothing here touches the chain: feed in nonce counts, take out frequencies, and give them to
//! [`Engine::set_override`](crate::Engine::set_override). The method is that of `bm13xx-chain` at
//! commit 69e5eb8, which describes it as the stock firmware's.

use crate::units::Hertz;

/// How a [`FreqSweep`] goes about it.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SweepConfig {
    /// How much a chip gets faster each round.
    pub step: Hertz,
    /// How many steps a chip goes back when it fails.
    pub back_off_steps: u32,
    /// How far below the chain's rate at the start a chip's nonce rate may fall, in percent of what
    /// is expected.
    pub chip_margin: f32,
    /// The same for the whole chain.
    pub chain_margin: f32,
    /// Largest difference between the mean clocks of two voltage domains, in percent.
    pub domain_spread: f32,
    /// Nonce rate the chain needs at the start, in percent.
    pub min_start_rate: f32,
    /// End after this many rounds without a gain.
    pub max_flat_rounds: u32,
    /// End when the mean clock gets here.
    pub target_mean: Hertz,
    /// Fastest clock for any chip.
    pub max: Hertz,
}

impl SweepConfig {
    /// Usual values for a chain that should average `target_mean`.
    pub const fn new(target_mean: Hertz) -> Self {
        Self {
            step: Hertz::khz(6250),
            back_off_steps: 2,
            chip_margin: 0.8,
            chain_margin: 1.0,
            domain_spread: 20.0,
            min_start_rate: 80.0,
            max_flat_rounds: 2,
            target_mean,
            max: Hertz(target_mean.0 / 4 * 5),
        }
    }
}

/// Why a [`FreqSweep`] cannot go on.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SweepError {
    /// Not one count for each chip.
    WrongLength,
    /// The chain is not healthy enough to begin; its nonce rate in percent.
    StartRateTooLow(f32),
    /// It has ended.
    Finished,
}

/// Whether there is more to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SweepState {
    /// Run the chips at [`FreqSweep::targets`] and count again.
    Running,
    /// [`FreqSweep::targets`] is the result.
    Done,
}

/// Raises each chip step by step for as long as its nonce rate holds.
#[derive(Debug, Clone, PartialEq)]
pub struct FreqSweep<const N: usize> {
    config: SweepConfig,
    domains: usize,
    len: usize,
    targets: [Hertz; N],
    last_good: [Hertz; N],
    done: [bool; N],
    /// Lowest rates for a chip and for the chain, once the first round has set them.
    limits: Option<(f32, f32)>,
    finished: bool,
    previous_mean: f32,
    flat_rounds: u32,
}

impl<const N: usize> FreqSweep<N> {
    /// Start from the present clocks, one for each chip, at most `N`.
    pub fn new(config: SweepConfig, clocks: &[Hertz], domains: usize) -> Self {
        let len = clocks.len().min(N);
        let mut targets = [Hertz(0); N];
        targets[..len].copy_from_slice(&clocks[..len]);
        Self {
            config,
            domains: domains.clamp(1, len.max(1)),
            len,
            targets,
            last_good: targets,
            done: [false; N],
            limits: None,
            finished: false,
            previous_mean: 0.0,
            flat_rounds: 0,
        }
    }

    /// The clocks to run at.
    pub fn targets(&self) -> &[Hertz] {
        &self.targets[..self.len]
    }

    /// Whether the sweep has ended.
    pub fn is_done(&self) -> bool {
        self.finished
    }

    /// Judge a round: nonces found and nonces expected, for each chip.
    pub fn round(&mut self, nonces: &[u32], expected: &[f32]) -> Result<SweepState, SweepError> {
        if self.finished {
            return Err(SweepError::Finished);
        }
        let n = self.len;
        if nonces.len() != n || expected.len() != n {
            return Err(SweepError::WrongLength);
        }
        // Luck above what is expected does not make up for another chip.
        let found = |i: usize| (nonces[i] as f32).min(expected[i].max(0.0));
        let percent = |found: f32, expected: f32| {
            if expected > 0.0 {
                100.0 * found / expected
            } else {
                0.0
            }
        };
        let all_expected = expected.iter().map(|e| e.max(0.0)).sum();
        let chain_rate = percent((0..n).map(found).sum(), all_expected);

        let Some((chip_limit, chain_limit)) = self.limits else {
            if chain_rate < self.config.min_start_rate {
                self.finished = true;
                return Err(SweepError::StartRateTooLow(chain_rate));
            }
            self.limits = Some((
                chain_rate - self.config.chip_margin,
                chain_rate - self.config.chain_margin,
            ));
            for i in 0..n {
                self.targets[i] = self.raised(self.targets[i]);
            }
            return Ok(SweepState::Running);
        };
        if chain_rate < chain_limit || self.domains_spread() {
            return Ok(self.finish());
        }
        let step = self.config.step.0;
        let back_off = step.saturating_mul(self.config.back_off_steps);
        for i in 0..n {
            if self.done[i] {
                continue;
            }
            if percent(found(i), expected[i]) < chip_limit {
                self.done[i] = true;
                self.targets[i] = Hertz(self.targets[i].0.saturating_sub(back_off).max(step));
                self.last_good[i] = self.targets[i];
            } else {
                self.last_good[i] = self.targets[i];
                if self.targets[i] >= self.config.max {
                    self.done[i] = true;
                } else {
                    self.targets[i] = self.raised(self.targets[i]);
                }
            }
        }
        let mean = mean_mhz(&self.last_good[..n]);
        let gain = mean * chain_rate / 100.0;
        if gain <= self.previous_mean {
            self.flat_rounds += 1;
        }
        self.previous_mean = gain;
        if self.done[..n].iter().all(|&done| done)
            || self.flat_rounds >= self.config.max_flat_rounds
            || mean >= self.config.target_mean.as_mhz_f32()
        {
            return Ok(self.finish());
        }
        Ok(SweepState::Running)
    }

    fn raised(&self, clock: Hertz) -> Hertz {
        Hertz(clock.0.saturating_add(self.config.step.0)).min(self.config.max)
    }

    fn domains_spread(&self) -> bool {
        let per_domain = self.len.div_ceil(self.domains).max(1);
        let means = self.targets().chunks(per_domain).map(mean_mhz);
        let (min, max) = means.fold((f32::MAX, 0f32), |(min, max), mean| {
            (min.min(mean), max.max(mean))
        });
        max > min * (100.0 + self.config.domain_spread) / 100.0
    }

    fn finish(&mut self) -> SweepState {
        self.targets = self.last_good;
        self.finished = true;
        SweepState::Done
    }
}

/// When a [`DomainGuard`] steps in.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DomainGuardConfig {
    /// Nonces a domain must be expected to have found before it is judged.
    pub min_nonces: f32,
    /// Part of the chain's nonce rate a domain has to reach.
    pub rate_ratio: f32,
    /// Part of the expected voltage below which a domain sags, if voltages are measured.
    pub voltage_ratio: f32,
    /// How much its chips are slowed down.
    pub step: Hertz,
    /// How often that may happen.
    pub max_slow_downs: u32,
}

impl Default for DomainGuardConfig {
    fn default() -> Self {
        Self {
            min_nonces: 2000.0,
            rate_ratio: 0.95,
            voltage_ratio: 0.97,
            step: Hertz::mhz(15),
            max_slow_downs: 2,
        }
    }
}

/// Finds the voltage domain that falls behind, because it gets too little voltage, so that its
/// chips can be slowed down.
#[derive(Debug, Clone, PartialEq)]
pub struct DomainGuard {
    config: DomainGuardConfig,
    domains: usize,
    slow_downs: u32,
}

impl DomainGuard {
    /// For a chain of this many domains.
    pub fn new(config: DomainGuardConfig, domains: usize) -> Self {
        Self {
            config,
            domains: domains.max(1),
            slow_downs: 0,
        }
    }

    /// How often it has stepped in.
    pub fn slow_downs(&self) -> u32 {
        self.slow_downs
    }

    /// The domain that falls behind most, if one does. `voltages`: the measured voltage of each
    /// domain and what it should be; with it, only a domain whose voltage sags counts.
    pub fn check(
        &mut self,
        nonces: &[u32],
        expected: &[f32],
        voltages: Option<(&[f32], f32)>,
    ) -> Option<usize> {
        let all: f32 = expected.iter().sum();
        if self.slow_downs >= self.config.max_slow_downs
            || nonces.len() != expected.len()
            || all <= 0.0
        {
            return None;
        }
        let total = |nonces: &[u32]| nonces.iter().map(|&n| n as f32).sum::<f32>();
        let least = total(nonces) / all * self.config.rate_ratio;
        let per_domain = nonces.len().div_ceil(self.domains).max(1);
        let sags = |domain: usize| match voltages {
            None => true,
            Some((volts, should)) => volts
                .get(domain)
                .is_some_and(|&v| v < should * self.config.voltage_ratio),
        };
        let domains = nonces.chunks(per_domain).zip(expected.chunks(per_domain));
        let (domain, _) = domains
            .enumerate()
            .map(|(domain, (nonces, expected))| {
                (domain, total(nonces), expected.iter().sum::<f32>())
            })
            .filter(|&(_, _, expected)| expected >= self.config.min_nonces)
            .map(|(domain, found, expected)| (domain, found / expected))
            .filter(|&(domain, rate)| rate < least && sags(domain))
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        self.slow_downs += 1;
        Some(domain)
    }

    /// Slow down every chip of a domain.
    pub fn slow_down(&self, clocks: &mut [Hertz], domain: usize) {
        let per_domain = clocks.len().div_ceil(self.domains).max(1);
        let step = self.config.step.0;
        let chips = clocks.iter_mut().skip(domain * per_domain).take(per_domain);
        for clock in chips {
            *clock = Hertz(clock.0.saturating_sub(step).max(step));
        }
    }
}

fn mean_mhz(clocks: &[Hertz]) -> f32 {
    let sum: f32 = clocks.iter().map(|clock| clock.as_mhz_f32()).sum();
    sum / clocks.len().max(1) as f32
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    /// Chips that lose `loss` of 10,000 nonces above their limit in MHz.
    fn nonces(sweep: &FreqSweep<8>, limits: &[u32], loss: u32) -> Vec<u32> {
        let pairs = sweep.targets().iter().zip(limits);
        pairs
            .map(|(clock, &limit)| {
                if clock.0 / 1_000_000 <= limit {
                    10_000
                } else {
                    10_000 - loss
                }
            })
            .collect()
    }

    fn run(limits: &[u32], loss: u32, config: SweepConfig, domains: usize) -> FreqSweep<8> {
        let start = std::vec![Hertz::mhz(400); limits.len()];
        let mut sweep = FreqSweep::new(config, &start, domains);
        let expected = std::vec![10_000.0; limits.len()];
        for _ in 0..1000 {
            let found = nonces(&sweep, limits, loss);
            if sweep.round(&found, &expected) == Ok(SweepState::Done) {
                return sweep;
            }
        }
        panic!("never ends");
    }

    #[test]
    fn each_chip_ends_two_steps_below_its_failure() {
        let sweep = run(
            &[450, 480, 1000, 420],
            100,
            SweepConfig::new(Hertz::mhz(600)),
            1,
        );
        // 450 MHz is the 8th step and good; 456.25 fails; two steps back is 443.75.
        assert_eq!(sweep.targets()[0], Hertz::khz(443_750));
        assert_eq!(sweep.targets()[3], Hertz::khz(412_500));
        assert!(sweep.targets()[2] > Hertz::mhz(480));
    }

    #[test]
    fn a_failing_chain_ends_at_the_last_good_clocks() {
        let sweep = run(&[430; 4], 500, SweepConfig::new(Hertz::mhz(600)), 1);
        assert_eq!(sweep.targets(), [Hertz::mhz(425); 4]);
        let mut sweep = sweep;
        assert_eq!(sweep.round(&[0; 4], &[1.0; 4]), Err(SweepError::Finished));
    }

    #[test]
    fn ends_at_the_target_or_the_limit() {
        let sweep = run(&[2000; 2], 0, SweepConfig::new(Hertz::mhz(450)), 1);
        assert_eq!(sweep.targets(), [Hertz::mhz(450); 2]);
    }

    #[test]
    fn a_sick_chain_is_not_tuned() {
        let mut sweep =
            FreqSweep::<8>::new(SweepConfig::new(Hertz::mhz(500)), &[Hertz::mhz(400)], 1);
        assert_eq!(sweep.round(&[1], &[1.0, 2.0]), Err(SweepError::WrongLength));
        assert_eq!(
            sweep.round(&[50], &[100.0]),
            Err(SweepError::StartRateTooLow(50.0))
        );
        assert!(sweep.is_done());
    }

    #[test]
    fn the_guard_finds_the_domain_that_sags() {
        let mut guard = DomainGuard::new(DomainGuardConfig::default(), 2);
        let expected = [3000.0; 4];
        assert_eq!(guard.check(&[3000; 4], &expected, None), None);
        let lagging = [3000, 3000, 2500, 2500];
        // It lags, but its voltage is right, so slowing it down would not help.
        assert_eq!(
            guard.check(&lagging, &expected, Some((&[1.2, 1.2], 1.2))),
            None
        );
        assert_eq!(
            guard.check(&lagging, &expected, Some((&[1.2, 1.1], 1.2))),
            Some(1)
        );
        assert_eq!(guard.check(&lagging, &expected, None), Some(1));
        assert_eq!(guard.slow_downs(), 2);
        assert_eq!(guard.check(&lagging, &expected, None), None);
        let mut clocks = [Hertz::mhz(500); 4];
        guard.slow_down(&mut clocks, 1);
        assert_eq!(clocks[1..3], [Hertz::mhz(500), Hertz::mhz(485)]);
    }

    #[test]
    fn too_few_nonces_say_nothing() {
        let mut guard = DomainGuard::new(DomainGuardConfig::default(), 2);
        assert_eq!(guard.check(&[100, 0], &[100.0, 100.0], None), None);
    }
}
