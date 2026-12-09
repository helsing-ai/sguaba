//! Angular velocity.
//!
//! An angle per time is not a length, so this is not a [`Vector`]. The cross product with a
//! [`Vector`] is one time dimension lower: `ω × r` is a velocity and `ω × v` an acceleration.

use core::marker::PhantomData;
use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

use typenum::{Integer, P1};
use uom::si::angular_velocity::radian_per_second;
use uom::si::f64::AngularVelocity as Rate;

#[cfg(any(test, feature = "approx"))]
use approx::{AbsDiffEq, RelativeEq};
#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

use crate::Vector3;
use crate::math::Rotation;
use crate::vectors::{LengthBasedComponents, Vector};

/// A rotation rate in the axes of `In`.
///
/// `In` is the frame of the components. It is not the body that rotates or the frame it rotates
/// against: `ω_ib` and `ω_nb` in body axes have one type.
#[derive(Debug)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct AngularVelocity<In> {
    pub(crate) inner: Vector3,
    #[cfg_attr(feature = "serde", serde(skip))]
    system: PhantomData<In>,
}

// manual impls to avoid requiring In: Clone + Copy + PartialEq
impl<In> Clone for AngularVelocity<In> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<In> Copy for AngularVelocity<In> {}
impl<In> PartialEq for AngularVelocity<In> {
    fn eq(&self, other: &Self) -> bool {
        self.inner == other.inner
    }
}

impl<In> AngularVelocity<In> {
    pub(crate) fn from_nalgebra_vector(inner: Vector3) -> Self {
        Self {
            inner,
            system: PhantomData,
        }
    }

    /// From components in radians per second, in the axis order of `In`.
    #[must_use]
    pub fn from_radians_per_second(components: [f64; 3]) -> Self {
        Self::from_nalgebra_vector(Vector3::from(components))
    }

    /// The components in radians per second, in the axis order of `In`.
    #[must_use]
    pub fn to_radians_per_second(&self) -> [f64; 3] {
        self.inner.into()
    }

    /// The magnitude of the rotation rate.
    #[must_use]
    pub fn magnitude(&self) -> Rate {
        Rate::new::<radian_per_second>(self.inner.norm())
    }

    /// The cross product with a position or a velocity: `ω × r` is a velocity and `ω × v` an
    /// acceleration.
    #[must_use]
    pub fn cross<Time>(&self, rhs: &Vector<In, Time>) -> Vector<In, <Time as Sub<P1>>::Output>
    where
        Time: Integer + Sub<P1>,
        Vector<In, Time>: LengthBasedComponents<In, Time>,
        <Time as Sub<P1>>::Output: Integer,
        Vector<In, <Time as Sub<P1>>::Output>: LengthBasedComponents<In, <Time as Sub<P1>>::Output>,
    {
        Vector::from_nalgebra_vector(self.inner.cross(&rhs.inner))
    }
}

impl<In> Default for AngularVelocity<In> {
    /// A zero rotation rate.
    fn default() -> Self {
        Self::from_nalgebra_vector(Vector3::zeros())
    }
}

impl<In> Add for AngularVelocity<In> {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::from_nalgebra_vector(self.inner + rhs.inner)
    }
}

impl<In> Sub for AngularVelocity<In> {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::from_nalgebra_vector(self.inner - rhs.inner)
    }
}

impl<In> Neg for AngularVelocity<In> {
    type Output = Self;
    fn neg(self) -> Self {
        Self::from_nalgebra_vector(-self.inner)
    }
}

impl<In> AddAssign for AngularVelocity<In> {
    fn add_assign(&mut self, rhs: Self) {
        self.inner += rhs.inner;
    }
}

impl<In> SubAssign for AngularVelocity<In> {
    fn sub_assign(&mut self, rhs: Self) {
        self.inner -= rhs.inner;
    }
}

impl<In> Mul<f64> for AngularVelocity<In> {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self::from_nalgebra_vector(self.inner * rhs)
    }
}

impl<In> Div<f64> for AngularVelocity<In> {
    type Output = Self;
    fn div(self, rhs: f64) -> Self {
        Self::from_nalgebra_vector(self.inner / rhs)
    }
}

#[cfg(any(test, feature = "approx"))]
impl<In> AbsDiffEq<Self> for AngularVelocity<In> {
    type Epsilon = <f64 as AbsDiffEq>::Epsilon;

    fn default_epsilon() -> Self::Epsilon {
        f64::default_epsilon()
    }

    fn abs_diff_eq(&self, other: &Self, epsilon: Self::Epsilon) -> bool {
        self.inner.abs_diff_eq(&other.inner, epsilon)
    }
}

#[cfg(any(test, feature = "approx"))]
impl<In> RelativeEq for AngularVelocity<In> {
    fn default_max_relative() -> Self::Epsilon {
        f64::default_max_relative()
    }

    fn relative_eq(
        &self,
        other: &Self,
        epsilon: Self::Epsilon,
        max_relative: Self::Epsilon,
    ) -> bool {
        self.inner.relative_eq(&other.inner, epsilon, max_relative)
    }
}

impl<From, To> Mul<AngularVelocity<To>> for Rotation<From, To> {
    type Output = AngularVelocity<From>;
    fn mul(self, rhs: AngularVelocity<To>) -> Self::Output {
        AngularVelocity::from_nalgebra_vector(self.inner.transform_vector(&rhs.inner))
    }
}

impl<From, To> Mul<Rotation<From, To>> for AngularVelocity<From> {
    type Output = AngularVelocity<To>;
    fn mul(self, rhs: Rotation<From, To>) -> Self::Output {
        AngularVelocity::from_nalgebra_vector(rhs.inner.inverse_transform_vector(&self.inner))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Coordinate;
    use crate::systems::{Ecef, NedComponents};
    use crate::vector::VelocityVector;
    use uom::si::angle::degree;
    use uom::si::f64::{Angle, Length};
    use uom::si::length::meter;

    crate::system!(struct TestNed using NED);
    crate::system!(struct TestFrd using FRD);

    #[test]
    fn the_cross_product_reduces_the_time_dimension() {
        let omega = AngularVelocity::<TestNed>::from_radians_per_second([0.0, 0.0, 1.0]);
        let north = Coordinate::<TestNed>::build(NedComponents {
            north: Length::new::<meter>(2.0),
            east: Length::new::<meter>(0.0),
            down: Length::new::<meter>(0.0),
        });
        let velocity: VelocityVector<TestNed> = omega.cross(&Vector::from(north));
        let [n, e, d] = velocity.to_cartesian().map(|v| v.value);
        assert!((n - 0.0).abs() < 1e-12, "north {n}");
        assert!((e - 2.0).abs() < 1e-12, "east {e}");
        assert!((d - 0.0).abs() < 1e-12, "down {d}");
    }

    #[test]
    fn a_rotation_turns_an_angular_velocity_as_it_turns_a_vector() {
        let rotation = unsafe {
            crate::math::Rotation::<TestNed, TestFrd>::tait_bryan_builder()
                .yaw(Angle::new::<degree>(30.))
                .pitch(Angle::new::<degree>(20.))
                .roll(Angle::new::<degree>(10.))
                .build()
        };
        let rate = AngularVelocity::<TestNed>::from_radians_per_second([1., 2., 3.]);
        let vector = Vector::<TestNed>::from(Coordinate::<TestNed>::build(NedComponents {
            north: Length::new::<meter>(1.),
            east: Length::new::<meter>(2.),
            down: Length::new::<meter>(3.),
        }));
        let turned = (rate * rotation).to_radians_per_second();
        let expected = (vector * rotation).to_cartesian().map(|c| c.value);
        for (a, b) in turned.iter().zip(expected) {
            assert!((a - b).abs() < 1e-12, "{turned:?} {expected:?}");
        }
        let back = (rotation * (rate * rotation)).to_radians_per_second();
        assert!(
            back.iter()
                .zip([1., 2., 3.])
                .all(|(a, b)| (a - b).abs() < 1e-12)
        );
    }

    #[test]
    fn rates_add_and_negate() {
        let a = AngularVelocity::<Ecef>::from_radians_per_second([1.0, 2.0, 3.0]);
        let b = AngularVelocity::<Ecef>::from_radians_per_second([0.5, 0.0, -1.0]);
        assert_eq!((a + b).to_radians_per_second(), [1.5, 2.0, 2.0]);
        assert_eq!((-a).to_radians_per_second(), [-1.0, -2.0, -3.0]);
        assert_eq!((a * 2.0).to_radians_per_second(), [2.0, 4.0, 6.0]);
        assert_eq!((a / 2.0).to_radians_per_second(), [0.5, 1.0, 1.5]);
        let mut b = a;
        b += a;
        assert_eq!(b.to_radians_per_second(), [2.0, 4.0, 6.0]);
    }
}
