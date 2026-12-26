use crate::{Error, Result, Voigt};

/// 等向性線彈性材料。
#[derive(Clone, Copy, Debug, PartialEq)]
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
