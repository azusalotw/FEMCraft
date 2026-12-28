use crate::{Error, Result, Voigt};
use serde::{Deserialize, Serialize};

/// 等向性線彈性材料。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Elastic {
    e: f64,
    nu: f64,
}

impl Elastic {
    pub fn new(e: f64, nu: f64) -> Result<Self> {
        if e.is_finite() && e > 0.0 && nu > -1.0 && nu < 0.5 { Ok(Self { e, nu }) } else { Err(Error::Material { e, nu }) }
    }

    /// 彈性模數 E。
    pub fn young(&self) -> f64 {
        self.e
    }

    /// Poisson 比 ν。
    pub fn poisson(&self) -> f64 {
        self.nu
    }

    pub fn shear(&self) -> f64 {
        self.e / (2.0 * (1.0 + self.nu))
    }

    /// 體積模數。
    pub fn bulk(&self) -> f64 {
        self.lambda() + 2.0 / 3.0 * self.shear()
    }

    /// 壓力波（縱波）波速 √((λ + 2G) / ρ)，是材料裡傳得最快的波。
    pub fn wave_speed(&self, density: f64) -> f64 {
        ((self.lambda() + 2.0 * self.shear()) / density).sqrt()
    }

    fn lambda(&self) -> f64 {
        self.e * self.nu / ((1.0 + self.nu) * (1.0 - 2.0 * self.nu))
    }

    /// 由應變算應力。
    pub fn stress(&self, strain: &Voigt) -> Voigt {
        let (g, volumetric) = (self.shear(), self.lambda() * (strain[0] + strain[1] + strain[2]));
        std::array::from_fn(|i| if i < 3 { volumetric + 2.0 * g * strain[i] } else { g * strain[i] })
    }

    /// 平面應力：由面內應變 11、22、12 算應力。
    pub fn plane_stress(&self, [e11, e22, g12]: [f64; 3]) -> [f64; 3] {
        let c = self.e / (1.0 - self.nu * self.nu);
        [c * (e11 + self.nu * e22), c * (e22 + self.nu * e11), self.shear() * g12]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(got: f64, want: f64) {
        assert!((got - want).abs() <= 1e-9 * want.abs().max(1.0), "得到 {got}，應為 {want}");
    }

    #[test]
    fn new_rejects_impossible_materials() {
        for (e, nu) in [(0.0, 0.3), (-1.0, 0.3), (f64::NAN, 0.3), (f64::INFINITY, 0.3), (1.0, 0.5), (1.0, -1.0)] {
            assert!(matches!(Elastic::new(e, nu), Err(Error::Material { .. })), "{e} {nu}");
        }
        assert_eq!(Elastic::new(1.0, 0.49), Ok(Elastic { e: 1.0, nu: 0.49 }));
    }

    /// E = 200、ν = 0.25 時 G = 80、λ = 80、K = 400/3，都可以手算。
    #[test]
    fn moduli_match_hand_calculation() {
        let m = Elastic::new(200.0, 0.25).unwrap();
        close(m.shear(), 80.0);
        close(m.lambda(), 80.0);
        close(m.bulk(), 400.0 / 3.0);
        close(m.wave_speed(2.4), 10.0);
    }

    #[test]
    fn stress_follows_hookes_law() {
        let m = Elastic::new(200.0, 0.25).unwrap();
        // 單軸應力 200：軸向應變 1，側向 -0.25。
        for (got, want) in m.stress(&[1.0, -0.25, -0.25, 0.0, 0.0, 0.0]).into_iter().zip([200.0, 0.0, 0.0, 0.0, 0.0, 0.0]) {
            close(got, want);
        }
        // 工程剪應變直接乘 G，而且不影響正應力。
        assert_eq!(m.stress(&[0.0, 0.0, 0.0, 1.0, 2.0, 3.0]), [0.0, 0.0, 0.0, 80.0, 160.0, 240.0]);
    }

    #[test]
    fn plane_stress_equals_the_solid_with_a_free_third_direction() {
        let m = Elastic::new(200.0, 0.25).unwrap();
        let (e11, e22, g12) = (0.3, -0.1, 0.2);
        // 第三方向的應變要讓 S33 = 0。
        let solid = m.stress(&[e11, e22, -0.25 / 0.75 * (e11 + e22), g12, 0.0, 0.0]);
        let plane = m.plane_stress([e11, e22, g12]);
        close(solid[2], 0.0);
        for (got, want) in plane.into_iter().zip([solid[0], solid[1], solid[3]]) {
            close(got, want);
        }
    }

    #[test]
    fn young_and_poisson_return_the_input() {
        let m = Elastic::new(200.0, 0.25).unwrap();
        assert_eq!((m.young(), m.poisson()), (200.0, 0.25));
    }
}
