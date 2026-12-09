//! Spatial operations expressed in mathematical language.
//!
//! This module provides type-safe wrappers around the mathematical constructs that underpin rigid
//! body transforms (quaternions, isometries, etc.). The mathematical representation gives maximal
//! power and flexibility to construct, combine, and use these transforms, but can be hard to grok
//! for people without a mathematics-oriented background. For an interface better suited for those
//! with a background in engineering, see [`mod engineering`](crate::engineering).
//!
//! The main type provided by this module is [`RigidBodyTransform`], which describes the
//! isometry (ie, rotation and translation) between two coordinate systems (see also
//! [`CoordinateSystem`]). [`RigidBodyTransform`] implements the various mathematical operations
//! you would expect such that you can multiply them together to combine them, take one's inverse,
//! and multiply with a [`Coordinate`] or [`Vector`] to apply the isometry to transform between
//! coordinate systems.
//!
//! This module also provides the [`Rotation`] type to represents unit quaternion based transforms
//! between coordinate systems (ie, they need no translation to convert between them).

use crate::coordinate_systems::Ecef;
use crate::coordinates::Coordinate;
use crate::float_math::FloatMath;
use crate::geodetic::Wgs84;
use crate::systems::EquivalentTo;
use crate::vectors::{LengthBasedComponents, Vector};
use crate::{
    Bearing, CoordinateSystem, Isometry3, Quaternion, UnitQuaternion, Vector3,
    systems::{EnuLike, NedLike},
};
use core::convert::From;
use core::fmt;
use core::fmt::{Display, Formatter};
use core::marker::PhantomData;
use core::ops::{Mul, Neg};
use nalgebra::{Matrix3, Rotation3, Translation3};
use typenum::Integer;
use uom::si::angle::radian;
use uom::si::f64::Angle;

#[cfg(any(test, feature = "approx"))]
use approx::{AbsDiffEq, RelativeEq};

#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

#[cfg(doc)]
use crate::{engineering, systems::FrdLike};

/// Defines a [rotation transform] between two [`CoordinateSystem`]s.
///
/// There are generally two ways to construct a rotation:
///
/// 1. by using [`engineering::Orientation::map_as_zero_in`] when you already have an
///    [`engineering::Orientation`];
/// 2. by using [Tait-Bryan angles](Rotation::from_tait_bryan_angles) to construct
///    arbitrary rotations.
///
/// Mathematically speaking, this is a type-safe wrapper around a [unit quaternion].
///
/// <div class="warning">
///
/// Note that this type implements `Deserialize` despite having `unsafe` constructors -- this is
/// because doing otherwise would be extremely unergonomic. However, when deserializing, the
/// coordinate system of the deserialized value is _not_ checked, so this is a foot-gun to be
/// mindful of.
///
/// </div>
///
/// <div class="warning">
///
/// Rotations can be chained with other transformations using `*` (ie, the [`Mul`] trait). However,
/// note that the order of the operands to `*` matter, and do not match the mathematical
/// convention. Specifically, matrix multiply for transforms (like rotations) traditionally have
/// the transform on the left and the vector to transform on the right. However, doing so here
/// would lead to a type signature of
///
/// ```rust,ignore
/// let _: Coordinate<To> = Rotation<From, To> * Coordinate<From>;
/// ```
///
/// Which violates the expectation that a matrix multiply eliminates the "middle" component (ie,
/// (m × n)(n × p) = (m × p)). So, we require that the rotation is on the _right_ to go from
/// `From` into `To`, and that the rotation is on the _left_ to go from `To` into `From` (ie, for
/// the inverse transform).
///
/// </div>
///
/// [rotation transform]: https://en.wikipedia.org/wiki/Rotation
/// [unit quaternion]: https://en.wikipedia.org/wiki/Versor
#[derive(Debug)]
#[cfg_attr(feature = "serde", derive(Serialize))]
// don't require From/To: Serialize since we skip it anyway
#[cfg_attr(feature = "serde", serde(bound = ""))]
// no need for the "inner": indirection
#[cfg_attr(feature = "serde", serde(transparent))]
pub struct Rotation<From, To> {
    /// This is _actually_ the rotation from `To` into `From`, because that's a much more natural
    /// constructor. This means that what we store here is equivalent to a rotation matrix whose
    /// rows are `From` and columns are `To` (rather than the other way around). If we want to
    /// convert a vector `x` from `From` to `To`, we can't do a straight matrix multiplication of
    /// the (equivalent) rotation matrix in `inner` with `x`, because that would yield (From x To) *
    /// (From x 1), which doesn't math. Instead, we need to matrix multiply the _inverse_ (which is
    /// transpose for a rotation matrix) of `inner` with `x`, which does work:
    ///
    /// ```text
    /// (From x To)-1 * (From x 1)
    /// (To x From) * (From x 1)
    /// (To x 1)
    /// ```
    ///
    /// In other words, we have to apply `inverse_transform`, not `transform`, for all conversions
    /// `From` -> `To`. If we want to go the other way (`To` -> `From`), we need to apply
    /// `transform`. You'll see this across the `impl Mul`s further down.
    pub(crate) inner: UnitQuaternion,
    #[cfg_attr(feature = "serde", serde(skip))]
    pub(crate) from: PhantomData<From>,
    #[cfg_attr(feature = "serde", serde(skip))]
    pub(crate) to: PhantomData<To>,
}

/// `q` scaled to unit length. A unit `q` keeps its bits. `None` for a zero or non-finite `q`.
fn unit(q: Quaternion) -> Option<UnitQuaternion> {
    let scale = q.coords.amax();
    if scale == 0.0 || !q.coords.iter().all(|c| c.is_finite()) {
        return None;
    }
    if (q.norm_squared() - 1.).abs() <= 1e-12 {
        return Some(UnitQuaternion::new_unchecked(q));
    }
    Some(UnitQuaternion::new_normalize(q / scale))
}

#[cfg(feature = "serde")]
fn deserialized<E: serde::de::Error>(q: Quaternion) -> Result<UnitQuaternion, E> {
    unit(q).ok_or_else(|| E::custom("the quaternion is zero or not finite"))
}

#[cfg(feature = "serde")]
impl<'de, From, To> Deserialize<'de> for Rotation<From, To> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        Ok(Self {
            inner: deserialized(Quaternion::deserialize(deserializer)?)?,
            from: PhantomData,
            to: PhantomData,
        })
    }
}

// manual impls of Clone and Copy to avoid requiring In: Copy + Clone
impl<From, To> Clone for Rotation<From, To> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<From, To> Copy for Rotation<From, To> {}

impl<From, To> PartialEq<Self> for Rotation<From, To> {
    fn eq(&self, other: &Self) -> bool {
        // `q` and `-q` are one rotation.
        self.inner.coords == other.inner.coords || self.inner.coords == -other.inner.coords
    }
}

impl<From, To> Display for Rotation<From, To> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "Quaternion: {}", self.inner)
    }
}

impl<To> Rotation<Ecef, To>
where
    To: CoordinateSystem<Convention = NedLike>,
{
    /// Constructs the rotation from [`Ecef`] to [`NedLike`] at the given latitude and longitude.
    ///
    /// The lat/lon is needed because the orientation of North with respect to ECEF depends on
    /// where on the globe you are.
    ///
    /// See also
    /// <https://en.wikipedia.org/wiki/Local_tangent_plane_coordinates#Local_north,_east,_down_(NED)_coordinates>.
    ///
    /// # Safety
    ///
    /// This function only produces a valid transform from [`Ecef`] to the NED-like `To` if
    /// [`Coordinate::<To>::origin()`](Coordinate::origin) lies at the provided lat/lon. If that is
    /// not the case, the returned `Rotation` will allow moving from [`Ecef`] to `To` without the
    /// appropriate transformation of the components of the input, leading to outputs that are
    /// typed to be in `To` but are in fact not.
    ///
    /// Furthermore, this function only applies rotation and _not_ translation, and is therefore
    /// not appropriate for turning [`Ecef`] into `To` on its own. See
    /// [`RigidBodyTransform::ecef_to_ned_at`].
    unsafe fn ecef_to_ned_at(latitude: impl Into<Angle>, longitude: impl Into<Angle>) -> Self {
        let phi = latitude.into().get::<radian>();
        let lambda = longitude.into().get::<radian>();

        let sin_phi = FloatMath::sin(phi);
        let cos_phi = FloatMath::cos(phi);
        let sin_lambda = FloatMath::sin(lambda);
        let cos_lambda = FloatMath::cos(lambda);

        // Equation 3 has column E, N, U
        // With N, E, D = N, E, -U
        // this yields
        let matrix = Matrix3::new(
            -cos_lambda * sin_phi,
            -sin_lambda,
            -cos_lambda * cos_phi,
            -sin_lambda * sin_phi,
            cos_lambda,
            -sin_lambda * cos_phi,
            cos_phi,
            0.,
            -sin_phi,
        );
        // Orthonormal with determinant +1, precondition for from_matrix_unchecked
        let rot = Rotation3::from_matrix_unchecked(matrix);

        Self {
            inner: UnitQuaternion::from_rotation_matrix(&rot),
            from: PhantomData,
            to: PhantomData,
        }
    }
}

impl<To> Rotation<Ecef, To>
where
    To: CoordinateSystem<Convention = EnuLike>,
{
    /// Constructs the rotation from [`Ecef`] to [`EnuLike`] at the given latitude and longitude.
    ///
    /// The lat/lon is needed because the orientation of East and North with respect to ECEF depends on
    /// where on the globe you are.
    ///
    /// See also
    /// <https://en.wikipedia.org/wiki/Local_tangent_plane_coordinates#Local_east,_north,_up_(ENU)_coordinates>.
    ///
    /// # Safety
    ///
    /// This function only produces a valid transform from [`Ecef`] to the ENU-like `To` if
    /// [`Coordinate::<To>::origin()`](Coordinate::origin) lies at the provided lat/lon. If that is
    /// not the case, the returned `Rotation` will allow moving from [`Ecef`] to `To` without the
    /// appropriate transformation of the components of the input, leading to outputs that are
    /// typed to be in `To` but are in fact not.
    ///
    /// Furthermore, this function only applies rotation and _not_ translation, and is therefore
    /// not appropriate for turning [`Ecef`] into `To` on its own. See
    /// [`RigidBodyTransform::ecef_to_enu_at`].
    unsafe fn ecef_to_enu_at(latitude: impl Into<Angle>, longitude: impl Into<Angle>) -> Self {
        let phi = latitude.into().get::<radian>();
        let lambda = longitude.into().get::<radian>();

        let sin_phi = FloatMath::sin(phi);
        let cos_phi = FloatMath::cos(phi);
        let sin_lambda = FloatMath::sin(lambda);
        let cos_lambda = FloatMath::cos(lambda);

        // Standard ENU transformation matrix from ECEF coordinates
        // East, North, Up = E, N, U (no column swapping or negation like NED)
        let matrix = Matrix3::new(
            -sin_lambda,
            -cos_lambda * sin_phi,
            cos_lambda * cos_phi,
            cos_lambda,
            -sin_lambda * sin_phi,
            sin_lambda * cos_phi,
            0.,
            cos_phi,
            sin_phi,
        );
        // Orthonormal with determinant +1, precondition for from_matrix_unchecked
        let rot = Rotation3::from_matrix_unchecked(matrix);

        Self {
            inner: UnitQuaternion::from_rotation_matrix(&rot),
            from: PhantomData,
            to: PhantomData,
        }
    }
}

/// Rotation between an [`EnuLike`] frame and [`NedLike`] frame at the same origin.
/// It is a half turn, so the same value converts either way.
// Inline because the function's body is optimized away to just fill out a constant return value.
#[inline]
fn swap_x_y_negate_z_quaternion() -> UnitQuaternion {
    const SWAP_X_Y_NEGATE_Z: [f64; 9] = [
        0.0, 1.0, 0.0, // swap x and y
        1.0, 0.0, 0.0, // swap x and y
        0.0, 0.0, -1.0, // negate z
    ];
    let m = Matrix3::from_row_slice(&SWAP_X_Y_NEGATE_Z);
    // `from_matrix` spends a few us iterating and returns the same quaternion to 2e-16, so skip it
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(m))
}

impl<From, To> Rotation<From, To>
where
    To: CoordinateSystem<Convention = EnuLike>,
{
    /// Converts a rotation from an [`EnuLike`] coordinate system into the equivalent rotation in the
    /// [`NedLike`] coordinate system that shares the same origin.
    ///
    /// # Safety
    ///
    /// This function only provides a valid rotation if the [`EnuLike`] and [`NedLike`] coordinate
    /// systems share the same origin. If this is not the case, the resulting rotation will lead to
    /// incorrect transformations.
    #[must_use]
    pub unsafe fn into_ned_equivalent<NedTo>(self) -> Rotation<From, NedTo>
    where
        NedTo: CoordinateSystem<Convention = NedLike>,
    {
        // Chain the rotations: From -> ENU -> NED
        Rotation {
            inner: self.inner * swap_x_y_negate_z_quaternion(),
            from: PhantomData::<From>,
            to: PhantomData::<NedTo>,
        }
    }
}

impl<From, To> Rotation<From, To>
where
    To: CoordinateSystem<Convention = NedLike>,
{
    /// Converts a rotation from a [`NedLike`] coordinate system into the equivalent rotation in the
    /// [`EnuLike`] coordinate system that shares the same origin.
    ///
    /// # Safety
    ///
    /// This function only provides a valid rotation if the [`NedLike`] and [`EnuLike`] coordinate
    /// systems share the same origin. If this is not the case, the resulting rotation will lead to
    /// incorrect transformations.
    #[must_use]
    pub unsafe fn into_enu_equivalent<EnuTo>(self) -> Rotation<From, EnuTo>
    where
        EnuTo: CoordinateSystem<Convention = EnuLike>,
    {
        // Chain the rotations: From -> NED -> ENU
        Rotation {
            inner: self.inner * swap_x_y_negate_z_quaternion(),
            from: PhantomData::<From>,
            to: PhantomData::<EnuTo>,
        }
    }
}

impl<From, To> Rotation<From, To> {
    /// Constructs a rotation from a rotation vector: an axis scaled by an angle in radians.
    ///
    /// `from_rotation_vector(v)` is [`Rotation::from_quaternion`] of `exp(v)`, and
    /// [`Rotation::to_rotation_vector`] is its inverse.
    ///
    /// # Safety
    ///
    /// The rotation vector must rotate from `From` to `To`, as for [`Rotation::from_quaternion`].
    #[must_use]
    pub unsafe fn from_rotation_vector(axis_angle: [f64; 3]) -> Self {
        // `sin(θ/2)/θ` keeps an angle that `from_scaled_axis` would round to zero.
        let v = Vector3::from(axis_angle);
        let theta = v.norm();
        let (w, scale) = match theta {
            0. => (1., 0.),
            _ => (
                FloatMath::cos(theta / 2.),
                FloatMath::sin(theta / 2.) / theta,
            ),
        };
        Self {
            inner: UnitQuaternion::new_normalize(Quaternion::from_parts(w, v * scale)).inverse(),
            from: PhantomData,
            to: PhantomData,
        }
    }

    /// The rotation vector of [`Rotation::from_rotation_vector`], with an angle in `[0, π]`.
    #[must_use]
    pub fn to_rotation_vector(&self) -> [f64; 3] {
        // `scaled_axis` is zero for a quaternion with no axis, which a NaN one has.
        if self.inner.coords.iter().any(|c| c.is_nan()) {
            return [f64::NAN; 3];
        }
        self.inner.inverse().scaled_axis().into()
    }

    /// The same rotation with a quaternion of unit length. Rounding moves a quaternion off unit
    /// length over many compositions.
    #[must_use]
    pub fn renormalized(&self) -> Self {
        Self {
            inner: UnitQuaternion::new_normalize(self.inner.into_inner()),
            ..*self
        }
    }

    /// Constructs a rotation between two [`CoordinateSystem`]s using ([intrinsic]) yaw, pitch, and
    /// roll [Tait-Bryan angles][tb].
    ///
    /// Perhaps counter-intuitively, this is the rotation _of_ `From` _in_ `To`. That is, it is the
    /// rotation that must be applied to points in `To` to place them in `From`.
    ///
    /// If your brain is more engineering-oriented, prefer the alternatives listed in the [type
    /// docs](Rotation).
    ///
    /// Perhaps counter-intuitively, the angles provided here should represent the rotation that
    /// must be applied to an object with zero [`Bearing`] **in `To`** to arrivate at a [`Bearing`]
    /// with the given angles **in `From`**. This is because we take the _inverse_ of this rotation
    /// to go from `From` into `To`, which in turn stems from mathematical norms.
    ///
    /// The three rotations are defined as follows:
    ///
    /// - yaw is rotation about the Z axis of `In`;
    /// - pitch is rotation about the Y axis; and
    /// - roll is rotation about the X axis.
    ///
    /// Since we are using [intrinsic] rotations (by convention given the naming of the arguments),
    /// pitch is with respect to the Y axis _after_ applying the yaw, and roll is with respect to X
    /// after applying both yaw and pitch.
    ///
    /// To determine the direction of rotation (ie, in which direction a positive angle goes), you
    /// can use the [right-hand rule for rotations][rhrot]: curl your fingers and stick your thumb
    /// out in the positive direction of the axis you want to check rotation around (eg, positive Z
    /// for yaw). The direction your fingers curl is the direction of (positive) rotation.
    ///
    /// Be aware that rotational angles have high ambiguities in literature and are easy to use
    /// wrong, especially because different fields tend to use the same term with different
    /// meanings (eg, "Euler angles" mean something else in aerospace than in mathematics).
    ///
    /// See also [`engineering::Orientation::from_tait_bryan_angles`].
    ///
    /// [intrinsic]: https://dominicplein.medium.com/extrinsic-intrinsic-rotation-do-i-multiply-from-right-or-left-357c38c1abfd
    /// [tb]: https://en.wikipedia.org/wiki/Euler_angles#Tait%E2%80%93Bryan_angles
    /// [aero]: https://en.wikipedia.org/wiki/Aircraft_principal_axes
    /// [enu]: https://en.wikipedia.org/wiki/Axes_conventions#World_reference_frames_for_attitude_description
    /// [rhrot]: https://en.wikipedia.org/wiki/Right-hand_rule#Rotations
    ///
    /// # Safety
    ///
    /// Calling this method asserts that the provided rotational angles represent a correct way to
    /// transform any input from `From` to `To` (and crucially, that no translation is needed). If
    /// this is _not_ the correct transform, then this allows moving values between different
    /// coordinate system types without adjusting the values correctly, leading to a defeat of
    /// their type safety.
    #[doc(alias = "from_nautical_angles")]
    #[doc(alias = "from_cardan_angles")]
    #[doc(alias = "from_ypr")]
    #[deprecated = "Prefer `tait_bryan_builder` to avoid argument-order confusion"]
    pub unsafe fn from_tait_bryan_angles(
        yaw: impl Into<Angle>,
        pitch: impl Into<Angle>,
        roll: impl Into<Angle>,
    ) -> Self {
        Self {
            // we have intrinstic Tait-Bryan angles, and we want to construct a unit quaternion.
            // Looking at the implementation, nalgebra::UnitQuaternion::from_euler_angles uses the
            // same construction as Wikipedia gives for "Euler angles (in 3-2-1 sequence) to
            // quaternion conversion":
            //
            // <https://en.wikipedia.org/wiki/Conversion_between_quaternions_and_Euler_angles#Euler_angles_(in_3-2-1_sequence)_to_quaternion_conversion>
            //
            // suggesting that it uses 3-2-1, so z-y-x, so Tait-Bryan not "classic" Euler angles.
            // furthermore, the naming of the arguments uses the words "roll", "pitch", and "yaw",
            // which suggests they represent z, y', and x'' (by convention), which matches the
            // documentation we've written for this function. so, we can simply pass our arguments
            // in unchanged (minding the order).
            //
            // it would be nice if nalgebra's docs were more explicit about this. if they do,
            // probably through one of these issues, we should update reasoning here accordingly to
            // instill more confidence.
            //
            // - https://github.com/dimforge/nalgebra/issues/1294
            // - https://github.com/dimforge/nalgebra/issues/1446
            inner: UnitQuaternion::from_euler_angles(
                roll.into().get::<radian>(),
                pitch.into().get::<radian>(),
                yaw.into().get::<radian>(),
            ),
            from: PhantomData::<From>,
            to: PhantomData::<To>,
        }
    }

    /// Asserts that the rotational transform from `From` to `To` is one that returns the original
    /// point or vector when applied.
    ///
    /// # Safety
    ///
    /// Like [`RigidBodyTransform::identity`], this allows you to claim that the "correct"
    /// rotational transform between the coordinate systems `From` and `To` is the identity
    /// function (and that no translation is needed). If this is _not_ the correct transform, then
    /// this allows moving values between different coordinate system types without adjusting the
    /// values correctly, leading to a defeat of their type safety.
    #[must_use]
    pub unsafe fn identity() -> Self {
        Self {
            inner: UnitQuaternion::identity(),
            from: PhantomData::<From>,
            to: PhantomData::<To>,
        }
    }

    /// Changes the target coordinate system of the rotation to `<NewTo>` with no changes to the
    /// rotational angles.
    ///
    /// This is useful when you have two coordinate systems that you know have exactly equivalent
    /// axes, and you need the types to "work out". This can be the case, for instance, when two
    /// crates have both separately declared a NED-like coordinate system centered on the same
    /// object, and you have a rotation from some coordinate system into one of them, but you want
    /// the end type to be in the other.
    ///
    /// This is not how you _generally_ want to convert between coordinate systems. For that,
    /// you'll want to use [`RigidBodyTransform`].
    ///
    /// This is exactly equivalent to re-constructing the rotation with the same rotational angles
    /// using `<NewTo>` instead of `<To>`, just more concise and legible. That is, it is exactly
    /// equal to:
    ///
    /// ```
    /// use sguaba::{system, math::Rotation};
    /// use uom::si::f64::Angle;
    /// use uom::si::angle::degree;
    /// use approx::assert_relative_eq;
    ///
    /// system!(struct PlaneFrd using NED);
    /// system!(struct PlaneNedFromCrate1 using NED);
    /// system!(struct PlaneNedFromCrate2 using NED);
    ///
    /// // SAFETY
    /// // we're claiming, without any factual basis for doing so,
    /// // that this _is_ the plane's orientation.
    /// let rotation_into_1 = unsafe {
    ///     Rotation::<PlaneFrd, PlaneNedFromCrate1>::from_tait_bryan_angles(
    ///       Angle::new::<degree>(30.),
    ///       Angle::new::<degree>(45.),
    ///       Angle::new::<degree>(90.),
    ///     )
    /// };
    ///
    /// let (yaw, pitch, roll) = rotation_into_1.to_tait_bryan_angles();
    /// assert_relative_eq!(
    ///     unsafe { Rotation::<PlaneFrd, PlaneNedFromCrate2>::from_tait_bryan_angles(yaw, pitch, roll) },
    ///     unsafe { rotation_into_1.is_also_into::<PlaneNedFromCrate2>() }
    /// );
    /// ```
    ///
    /// # Safety
    ///
    /// This asserts that the transform `From` to `To` is the same as the transform from `From` to
    /// `NewTo`. However, if that is _not_ the case, the resulting transform would allow violating
    /// type safety by moving, say, a coordinate into `NewTo` without correctly adjusting its
    /// values.
    #[must_use]
    pub unsafe fn is_also_into<NewTo>(self) -> Rotation<From, NewTo> {
        Rotation {
            inner: self.inner,
            from: self.from,
            to: PhantomData::<NewTo>,
        }
    }

    /// Changes the origin coordinate system of the rotation to `<NewFrom>` with no changes to the
    /// rotational angles.
    ///
    /// This is useful when you have two coordinate systems that you know have exactly equivalent
    /// axes, and you need the types to "work out". This can be the case, for instance, when two
    /// crates have both separately declared a NED-like coordinate system centered on the same
    /// object, and you have a rotation into some coordinate system from one of them, but need to
    /// transform from something typed to be in the other.
    ///
    /// This is not how you _generally_ want to convert between coordinate systems. For that,
    /// you'll want to use [`RigidBodyTransform`].
    ///
    /// This is exactly equivalent to re-constructing the rotation with the same rotational angles
    /// using `<NewFrom>` instead of `<From>`, just more concise and legible. That is, it is exactly
    /// equal to:
    ///
    /// ```
    /// use sguaba::{system, math::Rotation};
    /// use uom::si::f64::Angle;
    /// use uom::si::angle::degree;
    /// use approx::assert_relative_eq;
    ///
    /// system!(struct PlaneFrd using NED);
    /// system!(struct PlaneNedFromCrate1 using NED);
    /// system!(struct PlaneNedFromCrate2 using NED);
    ///
    /// // SAFETY
    /// // we're claiming, without any factual basis for doing so,
    /// // that this _is_ the plane's orientation.
    /// let rotation_into_1 = unsafe {
    ///     Rotation::<PlaneNedFromCrate1, PlaneFrd>::from_tait_bryan_angles(
    ///       Angle::new::<degree>(30.),
    ///       Angle::new::<degree>(45.),
    ///       Angle::new::<degree>(90.),
    ///     )
    /// };
    ///
    /// let (yaw, pitch, roll) = rotation_into_1.to_tait_bryan_angles();
    /// assert_relative_eq!(
    ///     unsafe { Rotation::<PlaneNedFromCrate2, PlaneFrd>::from_tait_bryan_angles(yaw, pitch, roll) },
    ///     unsafe { rotation_into_1.is_also_from::<PlaneNedFromCrate2>() }
    /// );
    /// ```
    ///
    /// # Safety
    ///
    /// This asserts that the transform `From` to `To` is the same as the transform from `NewFrom`
    /// to `To`. However, if that is _not_ the case, the resulting transform would allow violating
    /// type safety by moving, say, a coordinate from `NewFrom` without correctly adjusting its
    /// values.
    #[must_use]
    pub unsafe fn is_also_from<NewFrom>(self) -> Rotation<NewFrom, To> {
        Rotation {
            inner: self.inner,
            from: PhantomData::<NewFrom>,
            to: self.to,
        }
    }

    /// Casts the coordinate system type parameter `From` of the rotation to the equivalent
    /// coordinate system `AlsoFrom`.
    ///
    /// See [`EquivalentTo`] for details on when this is useful (and safe).
    ///
    /// Note that this performs no modifications to the transform itself, as that should be
    /// unnecessary when `EquivalentTo` is implemented.
    #[must_use]
    pub fn cast_type_of_from<AlsoFrom>(self) -> Rotation<AlsoFrom, To>
    where
        From: EquivalentTo<AlsoFrom>,
    {
        Rotation {
            inner: self.inner,
            from: PhantomData::<AlsoFrom>,
            to: self.to,
        }
    }

    /// Casts the coordinate system type parameter `To` of the rotation to the equivalent
    /// coordinate system `AlsoTo`.
    ///
    /// See [`EquivalentTo`] for details on when this is useful (and safe).
    ///
    /// Note that this performs no modifications to the rotation itself, as that should be
    /// unnecessary when `EquivalentTo` is implemented.
    #[must_use]
    pub fn cast_type_of_to<AlsoTo>(self) -> Rotation<From, AlsoTo>
    where
        To: EquivalentTo<AlsoTo>,
    {
        Rotation {
            inner: self.inner,
            from: self.from,
            to: PhantomData::<AlsoTo>,
        }
    }

    /// Returns the equal-but-opposite transform to this one.
    ///
    /// That is, a rotation _from_ the [`CoordinateSystem`] `To` _into_ the coordinate system
    /// `From`.
    #[must_use]
    pub fn inverse(&self) -> Rotation<To, From> {
        Rotation {
            inner: self.inner.inverse(),
            from: PhantomData::<To>,
            to: PhantomData::<From>,
        }
    }

    /// Linearly interpolate between this rotation and another one.
    ///
    /// Conceptually returns `self * (1.0 - t) + rhs * t`, i.e., the linear blend of the two
    /// rotations using the scalar value `t`.
    ///
    /// Note that this function inherently normalizes the underlying rotation such that it remains
    /// a unit quaternion.
    ///
    /// The value for `t` is not restricted to the range [0, 1].
    #[must_use]
    pub fn nlerp(&self, rhs: &Self, t: f64) -> Self {
        // `q` and `-q` are one rotation, and the blend needs the one nearer `self`.
        let rhs = match self.inner.coords.dot(&rhs.inner.coords) < 0. {
            true => UnitQuaternion::new_unchecked(-rhs.inner.into_inner()),
            false => rhs.inner,
        };
        Self {
            inner: self.inner.nlerp(&rhs, t),
            ..*self
        }
    }

    /// Returns the yaw-pitch-roll [Tait-Bryan angles][tb] that describe this rotation.
    ///
    /// See [`Rotation::from_tait_bryan_angles`] for documentation about the exact meaning of yaw,
    /// pitch, and roll here.
    ///
    /// The angles returned are, perhaps counter-intuitively but also in alignment with
    /// [`Rotation::from_tait_bryan_angles`], the rotations that must be performed to go from `To`
    /// _into_ `From`.
    ///
    /// [tb]: https://en.wikipedia.org/wiki/Euler_angles#Tait%E2%80%93Bryan_angles
    #[must_use]
    pub fn to_tait_bryan_angles(&self) -> (Angle, Angle, Angle) {
        let (roll, pitch, yaw) = self.inner.euler_angles();
        (
            Angle::new::<radian>(yaw),
            Angle::new::<radian>(pitch),
            Angle::new::<radian>(roll),
        )
    }

    /// Constructs a rotation from the components of a [versor] / unit quaternion.
    ///
    /// The components are given as `w` (the scalar/real part) and `[i, j, k]` (the
    /// vector/imaginary part).
    ///
    /// The quaternion should represent the rotation that transforms points in `From` into points
    /// in `To`. This is the intuitive "forward" direction matching the type parameters. The
    /// quaternion is normalized internally, so the input does not need to be exactly unit length.
    ///
    /// # Examples
    ///
    /// ```rust
    /// use approx::assert_relative_eq;
    /// use sguaba::{system, math::Rotation};
    /// use uom::si::{f64::Angle, angle::degree};
    ///
    /// system!(struct PlaneNed using NED);
    /// system!(struct PlaneFrd using FRD);
    ///
    /// // construct from Tait-Bryan angles
    /// let from_angles = unsafe {
    ///     Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
    ///         .yaw(Angle::new::<degree>(90.0))
    ///         .pitch(Angle::new::<degree>(45.0))
    ///         .roll(Angle::new::<degree>(5.0))
    ///         .build()
    /// };
    ///
    /// // extract quaternion and reconstruct
    /// let (w, i, j, k) = from_angles.to_quaternion();
    /// // SAFETY: We know that this quaternion is valid, as we got it from the rotation above.
    /// let from_quat = unsafe {
    ///     Rotation::<PlaneNed, PlaneFrd>::from_quaternion(w, i, j, k)
    /// };
    ///
    /// assert_relative_eq!(from_angles, from_quat);
    /// ```
    ///
    /// # Safety
    ///
    /// The caller must uphold two invariants:
    ///
    /// 1. The provided quaternion correctly rotates from `From` to `To` (and crucially, that no
    ///    translation is needed). If this is _not_ the correct transform, then this allows moving
    ///    values between different coordinate system types without adjusting the values correctly,
    ///    leading to a defeat of their type safety.
    ///
    /// 2. The quaternion must be non-zero (ie, not `(0, [0, 0, 0])`).
    ///    A zero quaternion has no meaningful rotation associated with it.
    ///    Non-unit quaternions (which don't represent rotations or orientations) are normalized
    ///    internally and may change their meaning.
    ///
    /// A non-finite quaternion gives a NaN rotation. [`Rotation::try_from_quaternion`] returns
    /// `None` instead.
    ///
    /// [versor]: https://en.wikipedia.org/wiki/Versor
    #[doc(alias = "from_versor")]
    #[must_use]
    pub unsafe fn from_quaternion(w: f64, i: f64, j: f64, k: f64) -> Self {
        debug_assert_ne!([w, i, j, k], [0.; 4], "Quaternion must be non-zero");
        let nan = UnitQuaternion::new_unchecked(Quaternion::from([f64::NAN; 4]));
        Self {
            inner: unit(Quaternion::new(w, i, j, k)).map_or(nan, |q| q.inverse()),
            from: PhantomData,
            to: PhantomData,
        }
    }

    /// [`Rotation::from_quaternion`], or `None` for a zero or non-finite quaternion.
    ///
    /// # Safety
    ///
    /// The quaternion must rotate from `From` to `To`, as for [`Rotation::from_quaternion`].
    #[doc(alias = "try_from_versor")]
    #[must_use]
    pub unsafe fn try_from_quaternion(w: f64, i: f64, j: f64, k: f64) -> Option<Self> {
        Some(Self {
            inner: unit(Quaternion::new(w, i, j, k))?.inverse(),
            from: PhantomData,
            to: PhantomData,
        })
    }

    /// Returns the components of the [unit quaternion] that rotates from `From` to `To` as
    /// `(w, [i, j, k])` where `w` is the scalar/real part and `[i, j, k]` is the vector / imaginary
    /// part.
    ///
    /// The returned quaternion represents the "forward" direction of this rotation, (ie, rotation
    /// required to go from `From` to `To`), matching the type parameters and the convention of
    /// [`Rotation::from_quaternion`].
    ///
    /// [unit quaternion]: https://en.wikipedia.org/wiki/Versor
    #[doc(alias = "to_versor")]
    #[must_use]
    pub fn to_quaternion(&self) -> (f64, f64, f64, f64) {
        let from_to = self.inner.inverse();
        let q = from_to.quaternion();
        (q.w, q.i, q.j, q.k)
    }

    /// Returns the [Euler angles] describing this rotation.
    ///
    /// The use of this method is discouraged as Eulers angles are both hard to work with and do
    /// not have a single, canonical definition across domains (eg, [in aerospace]).
    ///
    /// The angles returned are, perhaps counter-intuitively but in alignment with
    /// [`Rotation::from_tait_bryan_angles`], the rotations that must be performed to go
    /// from `To` _into_ `From`.
    ///
    /// [Euler angles]: https://en.wikipedia.org/wiki/Euler_angles
    /// [in aerospace]: https://en.wikipedia.org/wiki/Aircraft_principal_axes
    #[must_use]
    pub fn euler_angles(&self) -> (Angle, Angle, Angle) {
        let (roll, pitch, yaw) = self.inner.euler_angles();
        (
            Angle::new::<radian>(yaw),
            Angle::new::<radian>(pitch),
            Angle::new::<radian>(roll),
        )
    }

    /// Provides a type-safe builder for constructing a rotation from Tait-Bryan angles.
    ///
    /// This builder enforces the correct intrinsic order (yaw → pitch → roll) at compile time
    /// and provides named parameters to prevent argument order confusion.
    ///
    /// # Examples
    ///
    /// ```rust
    /// use sguaba::{system, math::Rotation};
    /// use uom::si::{f64::Angle, angle::degree};
    ///
    /// system!(struct PlaneNed using NED);
    /// system!(struct PlaneFrd using FRD);
    ///
    /// let rotation = unsafe {
    ///     Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
    ///         .yaw(Angle::new::<degree>(90.0))
    ///         .pitch(Angle::new::<degree>(45.0))
    ///         .roll(Angle::new::<degree>(5.0))
    ///         .build()
    /// };
    /// ```
    ///
    /// The following examples should fail to compile because the angles are not provided
    /// in the correct order:
    ///
    /// ```compile_fail
    /// # use sguaba::{system, math::Rotation};
    /// # use uom::si::{f64::Angle, angle::degree};
    /// # system!(struct PlaneNed using NED);
    /// # system!(struct PlaneFrd using FRD);
    /// // Cannot call pitch before yaw - pitch() method doesn't exist on NeedsYaw state
    /// let rotation = unsafe {
    ///     Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
    ///         .pitch(Angle::new::<degree>(45.0))
    ///         .yaw(Angle::new::<degree>(90.0))
    ///         .roll(Angle::new::<degree>(5.0))
    ///         .build()
    /// };
    /// ```
    ///
    /// ```compile_fail
    /// # use sguaba::{system, math::Rotation};
    /// # use uom::si::{f64::Angle, angle::degree};
    /// # system!(struct PlaneNed using NED);
    /// # system!(struct PlaneFrd using FRD);
    /// // Cannot call build before setting all angles - build() method doesn't exist on NeedsPitch state
    /// let rotation = unsafe {
    ///     Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
    ///         .yaw(Angle::new::<degree>(90.0))
    ///         .build()
    /// };
    /// ```
    ///
    /// ```compile_fail
    /// # use sguaba::{system, math::Rotation};
    /// # use uom::si::{f64::Angle, angle::degree};
    /// # system!(struct PlaneNed using NED);
    /// # system!(struct PlaneFrd using FRD);
    /// // Cannot call roll before pitch - roll() method doesn't exist on NeedsPitch state
    /// let rotation = unsafe {
    ///     Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
    ///         .yaw(Angle::new::<degree>(90.0))
    ///         .roll(Angle::new::<degree>(5.0))
    ///         .pitch(Angle::new::<degree>(45.0))
    ///         .build()
    /// };
    /// ```
    ///
    /// # Safety
    ///
    /// The builder's `build()` method is `unsafe` for the same reasons as
    /// [`from_tait_bryan_angles`](Self::from_tait_bryan_angles): you are asserting
    /// a relationship between coordinate systems `From` and `To`.
    pub fn tait_bryan_builder()
    -> tait_bryan_builder::TaitBryanBuilder<tait_bryan_builder::NeedsYaw, Rotation<From, To>> {
        tait_bryan_builder::TaitBryanBuilder::new()
    }
}

impl<From, To> Rotation<From, To> {
    /// Chains this rotation with another transform to produce a new combined transform that can
    /// transform directly from `From` to the final target coordinate system.
    ///
    /// This is equivalent to multiplication (`self * rhs`), but can be more readable when
    /// expressing a sequence of transforms. See also [`RigidBodyTransform::and_then`].
    pub fn and_then<Transform>(self, rhs: Transform) -> <Self as Mul<Transform>>::Output
    where
        Self: Mul<Transform>,
    {
        self * rhs
    }

    /// Transforms an element in [`CoordinateSystem`] `From` into `To`.
    #[doc(alias = "apply")]
    pub fn transform<T>(&self, in_from: T) -> <T as Mul<Self>>::Output
    where
        T: Mul<Self>,
    {
        in_from * *self
    }

    /// Transforms an element in [`CoordinateSystem`] `To` into `From`.
    ///
    /// This is equivalent to (but more efficient than) first inverting the transform with
    /// [`RigidBodyTransform::inverse`] and then calling [`RigidBodyTransform::transform`].
    #[doc(alias = "undo")]
    pub fn inverse_transform<T>(&self, in_to: T) -> <Self as Mul<T>>::Output
    where
        Self: Mul<T>,
    {
        *self * in_to
    }
}

#[cfg(any(test, feature = "approx"))]
impl<From, To> AbsDiffEq<Self> for Rotation<From, To> {
    type Epsilon = <f64 as AbsDiffEq>::Epsilon;

    fn default_epsilon() -> Self::Epsilon {
        UnitQuaternion::default_epsilon()
    }

    fn abs_diff_eq(&self, other: &Self, epsilon: Self::Epsilon) -> bool {
        let (q, r) = (self.inner.into_inner(), other.inner.into_inner());
        q.abs_diff_eq(&r, epsilon) || q.abs_diff_eq(&-r, epsilon)
    }
}

#[cfg(any(test, feature = "approx"))]
impl<From, To> RelativeEq for Rotation<From, To> {
    fn default_max_relative() -> Self::Epsilon {
        UnitQuaternion::default_max_relative()
    }

    fn relative_eq(
        &self,
        other: &Self,
        epsilon: Self::Epsilon,
        max_relative: Self::Epsilon,
    ) -> bool {
        let (q, r) = (self.inner.into_inner(), other.inner.into_inner());
        q.relative_eq(&r, epsilon, max_relative) || q.relative_eq(&-r, epsilon, max_relative)
    }
}

impl<From, To> Neg for Rotation<From, To> {
    type Output = Rotation<To, From>;

    fn neg(self) -> Self::Output {
        self.inverse()
    }
}

// Rotation<From, Over> * Rotation<Over, To> -> Rotation<From, To>
//
// self.inner is equivalent to a rotation matrix whose rows are `From` and columns are `Over`.
// rhs.inner is equivalent to a rotation matrix whose rows are `Over` and columns are `To`
// to arrive at a matrix whose rows are `From` and columns are `To` (which is what we store in
// `Rotation<From, To>`), we need:
//
//     (From x Over) * (Over x To)
//
// which is then self.inner * rhs.inner.
impl<From, Over, To> Mul<Rotation<Over, To>> for Rotation<From, Over> {
    type Output = Rotation<From, To>;

    fn mul(self, rhs: Rotation<Over, To>) -> Self::Output {
        Self::Output {
            inner: self.inner * rhs.inner,
            from: self.from,
            to: rhs.to,
        }
    }
}

// Rotation<From, To> * Bearing<To> -> Bearing<From>
impl<From, To> Mul<Bearing<To>> for Rotation<From, To>
where
    From: crate::systems::BearingDefined,
    To: crate::systems::BearingDefined,
{
    type Output = Bearing<From>;

    fn mul(self, rhs: Bearing<To>) -> Self::Output {
        (self * rhs.to_unit_vector())
            .bearing_at_origin()
            .expect("magnitude should still be 1 after rotation")
    }
}

// Bearing<From> * Rotation<From, To> -> Bearing<To>
impl<From, To> Mul<Rotation<From, To>> for Bearing<From>
where
    From: crate::systems::BearingDefined,
    To: crate::systems::BearingDefined,
{
    type Output = Bearing<To>;

    fn mul(self, rhs: Rotation<From, To>) -> Self::Output {
        (self.to_unit_vector() * rhs)
            .bearing_at_origin()
            .expect("magnitude should still be 1 after rotation")
    }
}

/// Defines a [rigid body transform][isometry] between two [`CoordinateSystem`]s.
///
/// A rigid transform may include both translation and [rotation](Rotation).
///
/// There are generally three ways to construct a rigid body transform:
///
/// 1. by using [`engineering::Pose::map_as_zero_in`] when you already have an
///    [`engineering::Pose`];
/// 2. by using [`RigidBodyTransform::ecef_to_ned_at`] when you wish to translate between [`Ecef`]
///    and a [`NedLike`] [`CoordinateSystem`]; or
/// 3. by using [`RigidBodyTransform::new`] to construct transforms from arbitrary translation and
///    rotation.
///
/// Mathematically speaking, this is a type-safe wrapper around an [Euclidian isometry][isometry].
///
/// Transforms can be chained with other transforms (including [`Rotation`]s) using `*` (ie, the
/// [`Mul`] trait) or with [`RigidBodyTransform::and_then`] (they're equivalent). They can also be
/// applied to [`Coordinate`], [`Vector`], and other types either by multiplication (or division
/// for inverse transforms) or by using [`RigidBodyTransform::transform`] (or
/// [`RigidBodyTransform::inverse_transform`]).
///
/// <div class="warning">
///
/// Note that this type implements `Deserialize` despite having `unsafe` constructors -- this is
/// because doing otherwise would be extremely unergonomic. However, when deserializing, the
/// coordinate system of the deserialized value is _not_ checked, so this is a foot-gun to be
/// mindful of.
///
/// </div>
///
/// <div class="warning">
///
/// The order of the operands to `*` matter, and do not match the mathematical convention.
/// Specifically, matrix multiply for transforms traditionally have the transform on the left and
/// the vector to transform on the right. However, doing so here would lead to a type signature of
///
/// ```rust,ignore
/// let _: Coordinate<To> = RigidBodyTransform<From, To> * Coordinate<From>;
/// ```
///
/// Which violates the expectation that a matrix multiply eliminates the "middle" component (ie,
/// (m × n)(n × p) = (m × p)). So, we require that the transform is on the _right_ to go from
/// `From` into `To`, and that the transform is on the _left_ to go from `To` into `From`.
///
/// </div>
///
/// [isometry]: https://en.wikipedia.org/wiki/Rigid_transformation
#[derive(Debug)]
#[cfg_attr(feature = "serde", derive(Serialize))]
// don't require From/To: Serialize since we skip it anyway
#[cfg_attr(feature = "serde", serde(bound = ""))]
// no need for the "inner": indirection
#[cfg_attr(feature = "serde", serde(transparent))]
pub struct RigidBodyTransform<From, To> {
    /// This is _actually_ the isometry from `To` into `From`, which means we need to take the
    /// _inverse_ transform to go from `From` into `To`. For more details about this, see the docs
    /// on `Rotation.inner`.
    pub(crate) inner: Isometry3,
    #[cfg_attr(feature = "serde", serde(skip))]
    pub(crate) from: PhantomData<From>,
    #[cfg_attr(feature = "serde", serde(skip))]
    pub(crate) to: PhantomData<To>,
}

#[cfg(feature = "serde")]
impl<'de, From, To> Deserialize<'de> for RigidBodyTransform<From, To> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut inner = Isometry3::deserialize(deserializer)?;
        inner.rotation = deserialized(inner.rotation.into_inner())?;
        Ok(Self {
            inner,
            from: PhantomData,
            to: PhantomData,
        })
    }
}

// manual impls of Clone and Copy to avoid requiring In: Copy + Clone
impl<From, To> Clone for RigidBodyTransform<From, To> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<From, To> Copy for RigidBodyTransform<From, To> {}

impl<To> RigidBodyTransform<Ecef, To>
where
    To: CoordinateSystem<Convention = NedLike>,
{
    /// Constructs the transformation from [`Ecef`] to [`NedLike`] at the given latitude and
    /// longitude.
    ///
    /// The lat/lon is needed because the orientation of North with respect to ECEF depends on
    /// where on the globe you are, and because the transform of something like (0, 0, 0) in
    /// [`NedLike`] into ECEF (and vice-verse) requires knowing the ECEF coordinates of this
    /// [`NedLike`]'s origin.
    ///
    /// See also
    /// <https://en.wikipedia.org/wiki/Local_tangent_plane_coordinates#Local_north,_east,_down_(NED)_coordinates>.
    ///
    /// # Safety
    ///
    /// This function only produces a valid transform from [`Ecef`] to the NED-like `To` if
    /// [`Coordinate::<To>::origin()`](Coordinate::origin) lies at the provided lat/lon. If that is
    /// not the case, the returned `RigidBodyTransform` will allow moving from [`Ecef`] to `To`
    /// without the appropriate transformation of the components of the input, leading to outputs
    /// that are typed to be in `To` but are in fact not.
    #[must_use]
    pub unsafe fn ecef_to_ned_at(position: &Wgs84) -> Self {
        let ecef = Coordinate::<Ecef>::from_wgs84(position);
        let translation = Vector::from(ecef);

        // SAFETY: same safety caveat as us + we will also apply the necessary translation.
        let rotation = unsafe { Rotation::ecef_to_ned_at(position.latitude, position.longitude) };

        // SAFETY: this is indeed a correct transform from ECEF to an NED at `position`.
        unsafe { Self::new(translation, rotation) }
    }
}

impl<To> RigidBodyTransform<Ecef, To>
where
    To: CoordinateSystem<Convention = EnuLike>,
{
    /// Constructs the transformation from [`Ecef`] to [`EnuLike`] at the given WGS84 position.
    ///
    /// The position is needed because the orientation of East and North with respect to ECEF depends on
    /// where on the globe you are.
    ///
    /// See also
    /// <https://en.wikipedia.org/wiki/Local_tangent_plane_coordinates#Local_east,_north,_up_(ENU)_coordinates>.
    ///
    /// # Safety
    ///
    /// This function only produces a valid transform from [`Ecef`] to the ENU-like `To` if
    /// [`Coordinate::<To>::origin()`](Coordinate::origin) lies at the provided position. If that is
    /// not the case, the returned `RigidBodyTransform` will allow moving from [`Ecef`] to `To`
    /// without the appropriate transformation of the components of the input, leading to outputs
    /// that are typed to be in `To` but are in fact not.
    #[must_use]
    pub unsafe fn ecef_to_enu_at(position: &Wgs84) -> Self {
        let ecef = Coordinate::<Ecef>::from_wgs84(position);
        let translation = Vector::from(ecef);

        // SAFETY: same safety caveat as us + we will also apply the necessary translation.
        let rotation = unsafe { Rotation::ecef_to_enu_at(position.latitude, position.longitude) };

        // SAFETY: this is indeed a correct transform from ECEF to an ENU at `position`.
        unsafe { Self::new(translation, rotation) }
    }
}

impl<From, To> RigidBodyTransform<From, To> {
    /// Constructs a transform directly from a translation and a rotation.
    ///
    /// The translation here should be what must be applied to coordinates and vectors in `To` to
    /// transform them into coordinates and vectors in `From`. In other words, the _inverse_ of
    /// this translation and rotation will be applied in the `transform` methods to go from `From`
    /// to `To`.
    ///
    /// # Safety
    ///
    /// This method is marked as `unsafe` for the same reason [`engineering::Pose::map_as_zero_in`]
    /// is; if you construct a transform incorrectly, it allows moving between different
    /// type-enforced coordinate systems without performing the correct conversions, leading to a
    /// defeat of type safety.
    #[must_use]
    pub unsafe fn new(translation: Vector<From>, rotation: Rotation<From, To>) -> Self {
        Self {
            inner: Isometry3::from_parts(Translation3::from(translation.inner), rotation.inner),
            from: PhantomData::<From>,
            to: PhantomData::<To>,
        }
    }

    /// Chains two transforms to produce a new transform that can transform directly from `From` to
    /// `NewTo`.
    ///
    /// ```rust
    /// use sguaba::{
    ///     system, Coordinate, Vector,
    ///     math::{RigidBodyTransform, Rotation},
    ///     systems::{Ecef, Wgs84},
    /// };
    /// use uom::si::f64::{Angle, Length};
    /// use uom::si::{angle::degree, length::meter};
    ///
    /// system!(struct PlaneFrd using FRD);
    /// system!(struct PlaneNed using NED);
    ///
    /// // we can construct a transform from ECEF to PlaneNed
    /// // (we can construct the ECEF from a WGS84 lat/lon)
    /// let location = Wgs84::builder()
    ///     .latitude(Angle::new::<degree>(0.)).expect("latitude is in-range")
    ///     .longitude(Angle::new::<degree>(10.))
    ///     .altitude(Length::new::<meter>(0.))
    ///     .build();
    ///
    /// // SAFETY: we're claiming that `location` is the location of `PlaneNed`'s origin.
    /// let ecef_to_ned = unsafe { RigidBodyTransform::ecef_to_ned_at(&location) };
    ///
    /// // we can also construct a (rotation) transform from PlaneNed to PlaneFrd
    /// // assuming we know what direction the plane is facing.
    /// // SAFETY: we're claiming that these angles are the orientation of the plane in NED.
    /// let ned_to_frd = unsafe {
    ///     Rotation::<PlaneNed, PlaneFrd>::from_tait_bryan_angles(
    ///         Angle::new::<degree>(0.),
    ///         Angle::new::<degree>(45.),
    ///         Angle::new::<degree>(23.),
    ///     )
    /// };
    ///
    /// // and we can chain the two to give us a single transform that goes
    /// // from ECEF to PlaneFrd in a single computation.
    /// let ecef_to_frd = ecef_to_ned.and_then(ned_to_frd);
    /// ```
    pub fn and_then<NewTo, Transform>(self, rhs: Transform) -> RigidBodyTransform<From, NewTo>
    where
        Self: Mul<Transform, Output = RigidBodyTransform<From, NewTo>>,
    {
        self * rhs
    }

    /// Asserts that the transform from `From` to `To` is one that returns the original point or
    /// vector when applied.
    ///
    /// # Safety
    ///
    /// This allows you to claim that the "correct" transform between the coordinate systems `From`
    /// and `To` is the identity function. If this is _not_ the correct transform, then this allows
    /// moving values between different coordinate system types without adjusting the values
    /// correctly, leading to a defeat of their type safety.
    #[must_use]
    pub unsafe fn identity() -> Self {
        unsafe { Self::new(Vector::zero(), Rotation::identity()) }
    }

    /// Casts the coordinate system type parameter `From` of the transform to the equivalent
    /// coordinate system `AlsoFrom`.
    ///
    /// See [`EquivalentTo`] for details on when this is useful (and safe).
    ///
    /// Note that this performs no modifications to the transform itself, as that should be
    /// unnecessary when `EquivalentTo` is implemented.
    #[must_use]
    pub fn cast_type_of_from<AlsoFrom>(self) -> RigidBodyTransform<AlsoFrom, To>
    where
        From: EquivalentTo<AlsoFrom>,
    {
        RigidBodyTransform {
            inner: self.inner,
            from: PhantomData::<AlsoFrom>,
            to: self.to,
        }
    }

    /// Casts the coordinate system type parameter `To` of the transform to the equivalent
    /// coordinate system `AlsoTo`.
    ///
    /// See [`EquivalentTo`] for details on when this is useful (and safe).
    ///
    /// Note that this performs no modifications to the transform itself, as that should be
    /// unnecessary when `EquivalentTo` is implemented.
    #[must_use]
    pub fn cast_type_of_to<AlsoTo>(self) -> RigidBodyTransform<From, AlsoTo>
    where
        To: EquivalentTo<AlsoTo>,
    {
        RigidBodyTransform {
            inner: self.inner,
            from: self.from,
            to: PhantomData::<AlsoTo>,
        }
    }

    /// Returns the equal-but-opposite transform to this one.
    ///
    /// That is, a transform _from_ the [`CoordinateSystem`] `To` _into_ the coordinate system
    /// `From`.
    #[must_use]
    pub fn inverse(&self) -> RigidBodyTransform<To, From> {
        RigidBodyTransform::<To, From> {
            inner: self.inner.inverse(),
            from: PhantomData,
            to: PhantomData,
        }
    }

    /// Linearly interpolate between this transform and another one.
    ///
    /// Conceptually returns `self * (1.0 - t) + rhs * t`, i.e., the linear blend of the two
    /// transforms using the scalar value `t`.
    ///
    /// Internally, this linearly interpolates the translation and rotation separately, and
    /// normalizes the rotation in the process (see [`Rotation::nlerp`]).
    ///
    /// The value for `t` is not restricted to the range [0, 1].
    #[must_use]
    pub fn lerp(&self, rhs: &Self, t: f64) -> Self {
        // SAFETY: if `self` and `rhs` are both correct transforms from `From` to `To`, lerping
        // between them should also be a valid transform.
        unsafe {
            Self::new(
                self.translation().lerp(&rhs.translation(), t),
                self.rotation().nlerp(&rhs.rotation(), t),
            )
        }
    }

    /// Returns the translation of [`Coordinate::origin`] in `To` relative to the
    /// [`Coordinate::origin`] in `From`.
    ///
    /// That is, perhaps counter-intuitively but in alignment with [`RigidBodyTransform::new`], the
    /// translation that must be performed to go from `To` _into_ `From`.
    #[must_use]
    pub fn translation(&self) -> Vector<From> {
        Vector::from_nalgebra_vector(self.inner.translation.vector)
    }

    /// Returns the rotation of the coordinate system `To` with respect to the coordinate system
    /// `From`.
    #[must_use]
    pub fn rotation(&self) -> Rotation<From, To> {
        Rotation {
            inner: self.inner.rotation,
            from: self.from,
            to: self.to,
        }
    }
}

impl<From, To> RigidBodyTransform<From, To> {
    /// Transforms an element in [`CoordinateSystem`] `From` into `To`.
    ///
    /// <div class="warning">
    ///
    /// Note that this transformation behaves differently for vectors than it does for coordinates.
    /// Following the convention in computer vision, a vector defines a displacement _without an
    /// explicit origin_. Thus, when transformed into a different coordinate system the
    /// displacement points in a different direction _but retains its length_. In other words,
    /// vectors are only subjected to the rotation part of the transform.
    ///
    /// Note further that a bearing is transformed exactly the way it would be if it were a unit
    /// vector in the direction of the bearing.
    ///
    /// </div>
    #[doc(alias = "apply")]
    pub fn transform<T>(&self, in_from: T) -> <T as Mul<Self>>::Output
    where
        T: Mul<Self>,
    {
        in_from * *self
    }

    /// Transforms an element in [`CoordinateSystem`] `To` into `From`.
    ///
    /// This is equivalent to (but more efficient than) first inverting the transform with
    /// [`RigidBodyTransform::inverse`] and then calling [`RigidBodyTransform::transform`].
    ///
    /// <div class="warning">
    ///
    /// Note that this transformation behaves differently for vectors than it does for coordinates.
    /// Following the convention in computer vision, a vector defines a displacement _without an
    /// explicit origin_. Thus, when transformed into a different coordinate system the
    /// displacement points in a different direction _but retains its length_. In other words,
    /// vectors are only subjected to the rotation part of the transform.
    ///
    /// Note further that a bearing is transformed exactly the way it would be if it were a unit
    /// vector in the direction of the bearing.
    ///
    /// </div>
    #[doc(alias = "undo")]
    pub fn inverse_transform<T>(&self, in_to: T) -> <Self as Mul<T>>::Output
    where
        Self: Mul<T>,
    {
        *self * in_to
    }
}

impl<From, To> PartialEq<Self> for RigidBodyTransform<From, To> {
    fn eq(&self, other: &Self) -> bool {
        self.inner.eq(&other.inner)
    }
}

impl<From, To> Display for RigidBodyTransform<From, To> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Position: {}, Orientation: {}",
            self.translation(),
            self.rotation()
        )
    }
}

impl<From, To> Neg for RigidBodyTransform<From, To> {
    type Output = RigidBodyTransform<To, From>;

    fn neg(self) -> Self::Output {
        self.inverse()
    }
}

// recall from the docs on `Rotation.inner` that conversions of `From` -> `To` use _inverse_
// transforms, and conversions from `To` -> `From` use regular `transform`.
//
// further recall that we want to have eliminated "dimensions" be adjacent in the input to match
// matrix expectations (ie, (m × n)(n × p) = (m × p)).

// Coordinate<From> * Rotation<From, To> -> Coordinate<To>
impl<From, To> Mul<Rotation<From, To>> for Coordinate<From> {
    type Output = Coordinate<To>;

    fn mul(self, rhs: Rotation<From, To>) -> Self::Output {
        Coordinate::from_nalgebra_point(rhs.inner.inverse_transform_point(&self.point))
    }
}

// Rotation<From, To> * Coordinate<To> -> Coordinate<From>
impl<From, To> Mul<Coordinate<To>> for Rotation<From, To> {
    type Output = Coordinate<From>;

    fn mul(self, rhs: Coordinate<To>) -> Self::Output {
        Coordinate::from_nalgebra_point(self.inner.transform_point(&rhs.point))
    }
}

impl<From, To, Time: Integer> Mul<Rotation<From, To>> for Vector<From, Time>
where
    Vector<To, Time>: LengthBasedComponents<To, Time>,
{
    type Output = Vector<To, Time>;

    fn mul(self, rhs: Rotation<From, To>) -> Self::Output {
        Vector::from_nalgebra_vector(rhs.inner.inverse_transform_vector(&self.inner))
    }
}

impl<From, To, Time: Integer> Mul<Vector<To, Time>> for Rotation<From, To>
where
    Vector<From, Time>: LengthBasedComponents<From, Time>,
{
    type Output = Vector<From, Time>;

    fn mul(self, rhs: Vector<To, Time>) -> Self::Output {
        Vector::from_nalgebra_vector(self.inner.transform_vector(&rhs.inner))
    }
}

impl<From, To> Mul<RigidBodyTransform<From, To>> for Coordinate<From> {
    type Output = Coordinate<To>;

    fn mul(self, rhs: RigidBodyTransform<From, To>) -> Self::Output {
        Coordinate::from_nalgebra_point(rhs.inner.inverse_transform_point(&self.point))
    }
}

impl<From, To> Mul<Coordinate<To>> for RigidBodyTransform<From, To> {
    type Output = Coordinate<From>;

    fn mul(self, rhs: Coordinate<To>) -> Self::Output {
        Coordinate::from_nalgebra_point(self.inner.transform_point(&rhs.point))
    }
}

impl<From, To, Time: Integer> Mul<RigidBodyTransform<From, To>> for Vector<From, Time>
where
    Vector<To, Time>: LengthBasedComponents<To, Time>,
{
    type Output = Vector<To, Time>;

    fn mul(self, rhs: RigidBodyTransform<From, To>) -> Self::Output {
        Vector::from_nalgebra_vector(rhs.inner.inverse_transform_vector(&self.inner))
    }
}

impl<From, To, Time: Integer> Mul<Vector<To, Time>> for RigidBodyTransform<From, To>
where
    Vector<From, Time>: LengthBasedComponents<From, Time>,
{
    type Output = Vector<From, Time>;

    fn mul(self, rhs: Vector<To, Time>) -> Self::Output {
        Vector::from_nalgebra_vector(self.inner.transform_vector(&rhs.inner))
    }
}

// RigidBodyTransform<From, To> * Bearing<To> -> Bearing<From>
impl<From, To> Mul<Bearing<To>> for RigidBodyTransform<From, To>
where
    From: crate::systems::BearingDefined,
    To: crate::systems::BearingDefined,
{
    type Output = Bearing<From>;

    fn mul(self, rhs: Bearing<To>) -> Self::Output {
        (self * rhs.to_unit_vector())
            .bearing_at_origin()
            .expect("magnitude should still be 1 after rotation")
    }
}

// Bearing<From> * RigidBodyTransform<From, To> -> Bearing<To>
impl<From, To> Mul<RigidBodyTransform<From, To>> for Bearing<From>
where
    From: crate::systems::BearingDefined,
    To: crate::systems::BearingDefined,
{
    type Output = Bearing<To>;

    fn mul(self, rhs: RigidBodyTransform<From, To>) -> Self::Output {
        (self.to_unit_vector() * rhs)
            .bearing_at_origin()
            .expect("magnitude should still be 1 after rotation")
    }
}

// RigidBodyTransform<From, Over> * RigidBodyTransform<Over, To> -> RigidBodyTransform<From, To>
//
// like for Rotation, a RigidBodyTransform is a matrix multiply. the same ordering of the operands
// should hold for RigidBodyTransform as did for Rotation to end up with the columns and rows
// adding up, so we maintain the order used there.
impl<From, Over, To> Mul<RigidBodyTransform<Over, To>> for RigidBodyTransform<From, Over> {
    type Output = RigidBodyTransform<From, To>;

    fn mul(self, rhs: RigidBodyTransform<Over, To>) -> Self::Output {
        Self::Output {
            inner: self.inner * rhs.inner,
            from: PhantomData::<From>,
            to: PhantomData::<To>,
        }
    }
}

// RigidBodyTransform<From, Over> * Rotation<Over, To> -> RigidBodyTransform<From, To>
//
// here, too, the same ordering of the operands to the matrix multiply hold
impl<From, Over, To> Mul<Rotation<Over, To>> for RigidBodyTransform<From, Over> {
    type Output = RigidBodyTransform<From, To>;

    fn mul(self, rhs: Rotation<Over, To>) -> Self::Output {
        Self::Output {
            inner: self.inner * rhs.inner,
            from: PhantomData::<From>,
            to: PhantomData::<To>,
        }
    }
}

// Rotation<From, Over> * RigidBodyTransform<Over, To> -> RigidBodyTransform<From, To>
//
// a rotation is an isometry with zero translation, so we can compose them directly
impl<From, Over, To> Mul<RigidBodyTransform<Over, To>> for Rotation<From, Over> {
    type Output = RigidBodyTransform<From, To>;

    fn mul(self, rhs: RigidBodyTransform<Over, To>) -> Self::Output {
        Self::Output {
            inner: self.inner * rhs.inner,
            from: PhantomData::<From>,
            to: PhantomData::<To>,
        }
    }
}

#[cfg(any(test, feature = "approx"))]
impl<From, To> AbsDiffEq<Self> for RigidBodyTransform<From, To> {
    type Epsilon = <f64 as AbsDiffEq>::Epsilon;

    fn default_epsilon() -> Self::Epsilon {
        Isometry3::default_epsilon()
    }

    fn abs_diff_eq(&self, other: &Self, epsilon: Self::Epsilon) -> bool {
        self.inner.abs_diff_eq(&other.inner, epsilon)
    }
}

#[cfg(any(test, feature = "approx"))]
impl<From, To> RelativeEq for RigidBodyTransform<From, To> {
    fn default_max_relative() -> Self::Epsilon {
        Isometry3::default_max_relative()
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

/// Unified builder for constructing both [`Rotation`] and [`engineering::Orientation`] from Tait-Bryan angles.
///
/// This builder enforces the intrinsic Tait-Bryan angle order (yaw → pitch → roll) at compile time
/// while providing named parameters to prevent argument order confusion.
///
/// The builder uses type states to ensure angles are set in the correct order and can construct
/// either a [`Rotation`] (with `unsafe`) or an [`engineering::Orientation`] (safe).
pub mod tait_bryan_builder {
    use super::*;
    use crate::engineering::Orientation;
    use core::marker::PhantomData;
    use uom::ConstZero;
    use uom::si::f64::Angle;

    /// State marker indicating yaw angle is needed next
    pub struct NeedsYaw;

    /// State marker indicating pitch angle is needed next
    pub struct NeedsPitch;

    /// State marker indicating roll angle is needed next
    pub struct NeedsRoll;

    /// State marker indicating all angles are set and ready to build
    pub struct Complete;

    /// Unified builder for Tait-Bryan angle construction with compile-time ordering enforcement.
    ///
    /// This builder ensures that Tait-Bryan angles are provided in the correct intrinsic order:
    /// yaw (rotation about Z), then pitch (rotation about Y'), then roll (rotation about X'').
    ///
    /// The builder can construct either [`engineering::Orientation`] or [`Rotation`] depending
    /// on the target type parameter.
    pub struct TaitBryanBuilder<State, Target> {
        yaw: Angle,
        pitch: Angle,
        roll: Angle,
        _state: PhantomData<State>,
        _target: PhantomData<fn() -> Target>,
    }

    // Manual implementations to avoid requiring derives on State and Target types
    impl<State, Target> Clone for TaitBryanBuilder<State, Target> {
        fn clone(&self) -> Self {
            *self
        }
    }

    impl<State, Target> Copy for TaitBryanBuilder<State, Target> {}

    impl<Target> core::fmt::Debug for TaitBryanBuilder<NeedsYaw, Target> {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            f.debug_struct("TaitBryanBuilder<NeedsYaw>").finish()
        }
    }

    impl<Target> core::fmt::Debug for TaitBryanBuilder<NeedsPitch, Target> {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            f.debug_struct("TaitBryanBuilder<NeedsPitch>")
                .field("yaw", &self.yaw)
                .finish()
        }
    }

    impl<Target> core::fmt::Debug for TaitBryanBuilder<NeedsRoll, Target> {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            f.debug_struct("TaitBryanBuilder<NeedsRoll>")
                .field("yaw", &self.yaw)
                .field("pitch", &self.pitch)
                .finish()
        }
    }

    impl<Target> core::fmt::Debug for TaitBryanBuilder<Complete, Target> {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            f.debug_struct("TaitBryanBuilder<Complete>")
                .field("yaw", &self.yaw)
                .field("pitch", &self.pitch)
                .field("roll", &self.roll)
                .finish()
        }
    }

    // State transition methods - these work for any target type
    impl<Target> TaitBryanBuilder<NeedsYaw, Target> {
        /// Creates a new builder needing a yaw angle.
        pub(crate) fn new() -> Self {
            Self {
                yaw: Angle::ZERO,
                pitch: Angle::ZERO,
                roll: Angle::ZERO,
                _state: PhantomData,
                _target: PhantomData,
            }
        }

        /// Sets the yaw angle (rotation about Z axis).
        ///
        /// In most coordinate systems, positive yaw rotates clockwise when viewed from above.
        /// The exact meaning depends on the specific coordinate system being used.
        pub fn yaw(mut self, angle: impl Into<Angle>) -> TaitBryanBuilder<NeedsPitch, Target> {
            self.yaw = angle.into();
            TaitBryanBuilder {
                yaw: self.yaw,
                pitch: self.pitch,
                roll: self.roll,
                _state: PhantomData,
                _target: PhantomData,
            }
        }
    }

    impl<Target> TaitBryanBuilder<NeedsPitch, Target> {
        /// Sets the pitch angle (rotation about Y' axis after yaw is applied).
        ///
        /// In most coordinate systems, positive pitch rotates the nose up.
        /// This is an intrinsic rotation applied after the yaw rotation.
        pub fn pitch(mut self, angle: impl Into<Angle>) -> TaitBryanBuilder<NeedsRoll, Target> {
            self.pitch = angle.into();
            TaitBryanBuilder {
                yaw: self.yaw,
                pitch: self.pitch,
                roll: self.roll,
                _state: PhantomData,
                _target: PhantomData,
            }
        }
    }

    impl<Target> TaitBryanBuilder<NeedsRoll, Target> {
        /// Sets the roll angle (rotation about X'' axis after yaw and pitch are applied).
        ///
        /// In most coordinate systems, positive roll rotates clockwise about the forward axis.
        /// This is an intrinsic rotation applied after both yaw and pitch rotations.
        pub fn roll(mut self, angle: impl Into<Angle>) -> TaitBryanBuilder<Complete, Target> {
            self.roll = angle.into();
            TaitBryanBuilder {
                yaw: self.yaw,
                pitch: self.pitch,
                roll: self.roll,
                _state: PhantomData,
                _target: PhantomData,
            }
        }
    }

    // Specialized build methods for each target type
    impl<In> TaitBryanBuilder<Complete, Orientation<In>> {
        /// Builds an [`engineering::Orientation`] from the provided Tait-Bryan angles.
        pub fn build(self) -> Orientation<In> {
            #[allow(deprecated)]
            Orientation::from_tait_bryan_angles(self.yaw, self.pitch, self.roll)
        }
    }

    impl<From, To> TaitBryanBuilder<Complete, Rotation<From, To>> {
        /// Builds a [`Rotation`] from the provided Tait-Bryan angles.
        ///
        /// # Safety
        ///
        /// This is `unsafe` because you are asserting a relationship between the coordinate
        /// systems `From` and `To`. The constructed rotation will allow type-safe conversion
        /// between these coordinate systems, so this assertion must be correct.
        ///
        /// Specifically, you are asserting that applying the yaw, pitch, and roll rotations
        /// (in that intrinsic order) to the axes of coordinate system `From` will align them
        /// with the axes of coordinate system `To`.
        pub unsafe fn build(self) -> Rotation<From, To> {
            unsafe {
                #[allow(deprecated)]
                Rotation::from_tait_bryan_angles(self.yaw, self.pitch, self.roll)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::builder::bearing::Components;
    use crate::coordinate_systems::{Ecef, Enu, Frd, Ned};
    use crate::coordinates::Coordinate;
    use crate::geodetic::Wgs84;
    use crate::math::{RigidBodyTransform, Rotation};
    use crate::util::BoundedAngle;
    use crate::vectors::Vector;
    use crate::{Bearing, Point3, Vector3, coordinate, vector};
    use approx::abs_diff_eq;
    use approx::assert_abs_diff_eq;
    use approx::assert_relative_eq;
    use rstest::rstest;
    use std::format;
    use uom::si::f64::{Angle, Length};
    use uom::si::{angle::degree, angle::radian, length::meter};

    fn m(meters: f64) -> Length {
        Length::new::<meter>(meters)
    }
    fn d(degrees: f64) -> Angle {
        Angle::new::<degree>(degrees)
    }

    system!(struct PlaneFrd using FRD);
    system!(struct PlaneNed using NED);
    system!(struct PlaneEnu using ENU);
    system!(struct PlaneBNed using NED);
    system!(struct SensorFrd using FRD);
    system!(struct EmitterFrd using FRD);

    #[rstest]
    // Given as coordinates System A -> Orientation of B in A -> System B
    // Yaw only
    #[case(
        Point3::new(1., 0., 0.),
        (d(0.), d(0.), d(0.)),
        Point3::new(1., 0., 0.)
    )]
    #[case(
        Point3::new(1., 0., 0.),
        (d(90.), d(0.), d(0.)),
        Point3::new(0., -1., 0.)
    )]
    #[case(
        Point3::new(1., 0., 0.),
        (d(180.), d(0.), d(0.)),
        Point3::new(-1., 0., 0.)
    )]
    #[case(
        Point3::new(1., 0., 0.),
        (d(270.), d(0.), d(0.)),
        Point3::new(0., 1., 0.)
    )]
    #[case(
        Point3::new(1., 0., 0.),
        (d(360.), d(0.), d(0.)),
        Point3::new(1., 0., 0.)
    )]
    // Pitch only
    #[case(
        Point3::new(1., 0., 0.),
        (d(0.), d(90.), d(0.)),
        Point3::new(0., 0., 1.)
    )]
    #[case(
        Point3::new(1., 0., 0.),
        (d(0.), d(180.), d(0.)),
        Point3::new(-1., 0., 0.)
    )]
    #[case(
        Point3::new(1., 0., 0.),
        (d(0.), d(270.), d(0.)),
        Point3::new(0., 0., -1.)
    )]
    #[case(
        Point3::new(1., 0., 0.),
        (d(0.), d(360.), d(0.)),
        Point3::new(1., 0., 0.)
    )]
    // Roll only
    #[case(  // No effect on x-axis
        Point3::new(1., 0., 0.),
        (d(0.), d(0.), d(69.)),
        Point3::new(1., 0., 0.)
    )]
    #[case(
        Point3::new(0., 1., 0.),
        (d(0.), d(0.), d(90.)),
        Point3::new(0., 0., -1.)
    )]
    #[case(
        Point3::new(0., 1., 0.),
        (d(0.), d(0.), d(180.)),
        Point3::new(0., -1., 0.)
    )]
    #[case(
        Point3::new(0., 1., 0.),
        (d(0.), d(0.), d(270.)),
        Point3::new(0., 0., 1.)
    )]
    #[case(
        Point3::new(0., 1., 0.),
        (d(0.), d(0.), d(360.)),
        Point3::new(0., 1., 0.)
    )]
    // Rotate pitch and yaw
    // Front axis now points left
    #[case(
        Point3::new(1., 0., 0.),
        (d(90.), d(180.), d(0.)),
        Point3::new(0., -1., 0.)
    )]
    // Right axis now points backwards
    #[case(
        Point3::new(0., 1., 0.),
        (d(90.), d(180.), d(0.)),
        Point3::new(-1., 0., 0.)
    )]
    // Downward axis now points up
    #[case(
        Point3::new(0., 0., 1.),
        (d(90.), d(180.), d(0.)),
        Point3::new(0., 0., -1.)
    )]
    // front-axis is now to the right and 45 degrees up
    #[case(
        Point3::new(0., 10., 0.),
        (d(90.), d(45.), d(0.)),
        Point3::new(7.0710678118654755, 0., 7.071067811865475)
    )]
    // front-axis is now to the right and 45 degrees up
    #[case(
        Point3::new(10., 0., 0.),
        (d(90.), d(45.), d(0.)),
        Point3::new(0., -10., 0.)
    )]
    // Rotate all three axis
    #[case(
        Point3::new(- 0.00028087357950656866, 10.000385238610235, - 2.2283317053339857e-5),
        (d(39.), d(45.), d(55.)),
        Point3::new(4.450, 8.103, - 3.814)
    )]
    /// Test that we can transform a coordinate in FRD system A to the equivalent coordinate in FRD system B, given the orientation of B in A.
    fn earth_bound_and_frd_coordinate_transforms_work(
        #[case] point_in_a: Point3,
        #[case] ypr: (Angle, Angle, Angle),
        #[case] point_in_b: Point3,
    ) {
        let (yaw, pitch, roll) = ypr;
        let frd_orientation = unsafe {
            Rotation::<SensorFrd, EmitterFrd>::tait_bryan_builder()
                .yaw(yaw)
                .pitch(pitch)
                .roll(roll)
                .build()
        };

        // Sanity-check that to_tait_bryan_angles does what we expect, but only if we're already
        // giving normalized input (otherwise the unit quaternion will do it for us and the
        // comparison will fail).
        if pitch <= d(90.) {
            let (y, p, r) = frd_orientation.to_tait_bryan_angles();
            for (a, b) in [(y, yaw), (p, pitch), (r, roll)] {
                assert_abs_diff_eq!(&BoundedAngle::new(a), &BoundedAngle::new(b));
            }
        }

        // Orientation transform works between FRD coordinates
        let frd_a = Coordinate::<SensorFrd>::from_nalgebra_point(point_in_a);
        let frd_b = frd_orientation.transform(frd_a);
        let frd_a_again = frd_orientation.inverse_transform(frd_b);
        assert_relative_eq!(
            frd_b,
            Coordinate::<EmitterFrd>::from_nalgebra_point(point_in_b),
        );
        assert_relative_eq!(frd_a_again, frd_a);

        let (yaw_converted, pitch_converted, roll_converted) = frd_orientation.euler_angles();
        let frd_orientation_converted = unsafe {
            Rotation::<SensorFrd, EmitterFrd>::tait_bryan_builder()
                .yaw(yaw_converted)
                .pitch(pitch_converted)
                .roll(roll_converted)
                .build()
        };
        assert_relative_eq!(frd_orientation, frd_orientation_converted);

        // Orientation works between NED and FRD coordinates
        let ned_orientation = unsafe {
            Rotation::<Ned, Frd>::tait_bryan_builder()
                .yaw(yaw)
                .pitch(pitch)
                .roll(roll)
                .build()
        };

        let ned = Coordinate::<Ned>::from_nalgebra_point(point_in_a);
        let frd = ned_orientation.transform(ned);
        let ned_again = ned_orientation.inverse_transform(frd);
        assert_relative_eq!(frd, Coordinate::<Frd>::from_nalgebra_point(point_in_b));
        assert_relative_eq!(ned_again, ned);

        // Use the point in b as translation. Could be arbitrary point instead.
        let translation = Vector3::new(1., 0., 0.);
        // NED pose does the same thing but adds a translation
        let ned_pose = unsafe {
            RigidBodyTransform::<Ned, Frd>::new(
                Vector::from_nalgebra_vector(translation),
                ned_orientation,
            )
        };

        let frd_after_pose = ned_pose.transform(ned);
        assert_relative_eq!(
            frd_after_pose,
            frd - ned_orientation.transform(Vector::<Ned>::from_nalgebra_vector(translation)),
        );
        // Check from FRD to NED
        let ned_again_after_pose = ned_pose.inverse_transform(frd_after_pose);
        assert_relative_eq!(ned, ned_again_after_pose);

        // Check that orientation works between ENU and FRD coordinates. These work with the
        // same test cases because Rotation::<Ned, Frd> and Rotation::<Enu, Frd> build the
        // same quaternions.
        let enu_orientation = unsafe {
            Rotation::<Enu, Frd>::tait_bryan_builder()
                .yaw(yaw)
                .pitch(pitch)
                .roll(roll)
                .build()
        };

        let enu = Coordinate::<Enu>::from_nalgebra_point(point_in_a);
        let frd = enu_orientation.transform(enu);
        let enu_again = enu_orientation.inverse_transform(frd);
        assert_relative_eq!(frd, Coordinate::<Frd>::from_nalgebra_point(point_in_b));
        assert_relative_eq!(enu_again, enu);

        // Use the point in b as translation. Could be arbitrary point instead.
        let translation = Vector3::new(1., 0., 0.);
        // ENU pose does the same thing but adds a translation
        let enu_pose = unsafe {
            RigidBodyTransform::<Enu, Frd>::new(
                Vector::from_nalgebra_vector(translation),
                enu_orientation,
            )
        };

        let frd_after_pose = enu_pose.transform(enu);
        assert_relative_eq!(
            frd_after_pose,
            frd - enu_orientation.transform(Vector::<Enu>::from_nalgebra_vector(translation)),
        );
        // Check from FRD to ENU
        let enu_again_after_pose = enu_pose.inverse_transform(frd_after_pose);
        assert_relative_eq!(enu, enu_again_after_pose)
    }

    #[test]
    fn orientation_multiplication_works() {
        // Transforms a NED to an FRD coordinate of an object with this yaw, pitch, roll.
        let ned_to_frd = unsafe {
            Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
                .yaw(d(90.))
                .pitch(d(90.))
                .roll(d(0.))
                .build()
        };

        // Transforms a ECEF coordinate to a NED coordinate for a NED at a particular latitude and longitude.
        let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(d(52.), d(-3.)) };

        // Chains both transformations to transform a ECEF coordinate to a Frd Coordinate via NED.
        let ecef_to_frd = ecef_to_ned * ned_to_frd;

        let forward = coordinate!(f = m(1.), r = m(0.), d = m(0.); in PlaneFrd);
        let right = coordinate!(f = m(0.), r = m(1.), d = m(0.); in PlaneFrd);
        let down = coordinate!(f = m(0.), r = m(0.), d = m(1.); in PlaneFrd);

        // check that the FRD axis are at the right spots in NED.
        let forward_in_ned = ned_to_frd.inverse_transform(forward);
        let right_in_ned = ned_to_frd.inverse_transform(right);
        let down_in_ned = ned_to_frd.inverse_transform(down);

        assert_relative_eq!(
            forward_in_ned,
            -coordinate!(n = m(0.), e = m(0.), d = m(1.))
        );
        assert_relative_eq!(right_in_ned, -coordinate!(n = m(1.), e = m(0.), d = m(0.)));
        assert_relative_eq!(down_in_ned, coordinate!(n = m(0.), e = m(1.), d = m(0.)));

        // Turn the NED to ECEF
        let forward_in_ecef = ecef_to_ned.inverse_transform(forward_in_ned);
        let right_in_ecef = ecef_to_ned.inverse_transform(right_in_ned);
        let down_in_ecef = ecef_to_ned.inverse_transform(down_in_ned);

        // check that the inverse works
        let frd_to_ecef = ecef_to_frd.inverse();

        // Check that the chain did the same.
        assert_relative_eq!(forward_in_ecef, ecef_to_frd.inverse_transform(forward));
        assert_relative_eq!(
            frd_to_ecef.transform(forward),
            ecef_to_frd.inverse_transform(forward)
        );

        assert_relative_eq!(right_in_ecef, ecef_to_frd.inverse_transform(right));
        assert_relative_eq!(
            frd_to_ecef.transform(right),
            ecef_to_frd.inverse_transform(right)
        );

        assert_relative_eq!(down_in_ecef, ecef_to_frd.inverse_transform(down));
        assert_relative_eq!(
            frd_to_ecef.transform(down),
            ecef_to_frd.inverse_transform(down)
        );

        // Now test if we can go to another FRD

        // Pose of a second frd in another ned
        let ned_to_frd_2 = unsafe {
            Rotation::<PlaneBNed, SensorFrd>::tait_bryan_builder()
                .yaw(d(-45.))
                .pitch(d(0.))
                .roll(d(0.))
                .build()
        };
        // NED of the other FRDs object
        let ecef_to_ned_2 =
            unsafe { Rotation::<Ecef, PlaneBNed>::ecef_to_ned_at(d(54.), d(-3.67)) };

        let ecef_to_frd_2 = ecef_to_ned_2 * ned_to_frd_2;

        // What is the orientation of 2 in 1?
        let frd_1_to_frd_2 = ecef_to_frd.inverse() * ecef_to_frd_2;

        // Manually do the transforms
        let forward_in_ned_2 = ecef_to_ned_2.transform(forward_in_ecef);
        let right_in_ned_2 = ecef_to_ned_2.transform(right_in_ecef);
        let down_in_ned_2 = ecef_to_ned_2.transform(down_in_ecef);

        let forward_in_frd_2 = ned_to_frd_2.transform(forward_in_ned_2);
        let right_in_frd_2 = ned_to_frd_2.transform(right_in_ned_2);
        let down_in_frd_2 = ned_to_frd_2.transform(down_in_ned_2);

        let forward_chained = frd_1_to_frd_2.transform(forward);
        let right_chained = frd_1_to_frd_2.transform(right);
        let down_chained = frd_1_to_frd_2.transform(down);

        // Now check if the chained transform did the same thing.
        assert_relative_eq!(forward_in_frd_2, forward_chained);
        assert_relative_eq!(right_in_frd_2, right_chained);
        assert_relative_eq!(down_in_frd_2, down_chained);
    }

    impl From<&nav_types::ECEF<f64>> for Coordinate<Ecef> {
        fn from(value: &nav_types::ECEF<f64>) -> Self {
            coordinate!(x = m(value.x()), y = m(value.y()), z = m(value.z()))
        }
    }

    #[rstest]
    #[case(d(47.9948211), d(7.8211606), m(1000.))]
    #[case(d(67.112282), d(19.880389), m(0.))]
    #[case(d(84.883074), d(-29.160550), m(2000.))]
    #[case(d(-27.270950), d(143.722880), m(100.))]
    fn orientation_ecef_to_ned_construction(
        #[case] lat: Angle,
        #[case] long: Angle,
        #[case] alt: Length,
    ) {
        // This test uses nav_types to check if the computations match.

        let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(lat, long) };

        let location = nav_types::WGS84::from_degrees_and_meters(
            lat.get::<degree>(),
            long.get::<degree>(),
            alt.get::<meter>(),
        );
        let location_ecef = nav_types::ECEF::from(location);

        let north = nav_types::NED::new(1., 0., 0.);
        let east = nav_types::NED::new(0., 1., 0.);
        let down = nav_types::NED::new(0., 0., 1.);
        let origin = nav_types::NED::new(0., 0., 0.);

        // Get the axis points of the NED local in ECEF using nav_types.
        let ned_origin_in_ecef = location_ecef + origin;
        let ned_origin_in_ecef = Coordinate::<Ecef>::from(&ned_origin_in_ecef);

        let ned_north_in_ecef = location_ecef + north;
        let ned_north_in_ecef = Coordinate::<Ecef>::from(&ned_north_in_ecef);

        let ned_east_in_ecef = location_ecef + east;
        let ned_east_in_ecef = Coordinate::<Ecef>::from(&ned_east_in_ecef);

        let ned_down_in_ecef = location_ecef + down;
        let ned_down_in_ecef = Coordinate::<Ecef>::from(&ned_down_in_ecef);

        // The orientation part does not perform the translation from earth center to NED origin.
        // Nav_types does. This is why we subtract the NED origin for testing the orientation.

        let result_origin = ecef_to_ned.inverse_transform(Coordinate::<PlaneNed>::origin());
        // The origin is not changed because this is only the orientation, not pose.
        //  Ie. there is no translation between ECEF and PlaneNed. The plane is at the center of the earth on this test.
        assert_relative_eq!(Coordinate::<Ecef>::origin(), result_origin);
        assert_relative_eq!(
            ecef_to_ned.transform(Coordinate::<Ecef>::origin()),
            Coordinate::<PlaneNed>::origin()
        );

        let point_on_north =
            Coordinate::<PlaneNed>::origin() + Vector::<PlaneNed>::ned_north_axis();
        let result_north = ecef_to_ned.inverse_transform(point_on_north);
        // nav_types does the NED at the correct position and not the center of the earth. We remove the translation here.
        let expected_north = ned_north_in_ecef - ned_origin_in_ecef;
        assert_relative_eq!(result_north, Coordinate::<Ecef>::origin() + expected_north);

        let point_on_east = Coordinate::<PlaneNed>::origin() + Vector::<PlaneNed>::ned_east_axis();
        let result_east = ecef_to_ned.inverse_transform(point_on_east);
        // nav_types does the NED at the correct position and not the center of the earth. We remove the translation here.
        let expected_east = ned_east_in_ecef - ned_origin_in_ecef;
        assert_relative_eq!(result_east, Coordinate::<Ecef>::origin() + expected_east);

        let point_on_down = Coordinate::<PlaneNed>::origin() + Vector::<PlaneNed>::ned_down_axis();
        let result_down = ecef_to_ned.inverse_transform(point_on_down);
        // nav_types does the NED at the correct position and not the center of the earth. We remove the translation here.
        let expected_down = ned_down_in_ecef - ned_origin_in_ecef;
        assert_relative_eq!(result_down, Coordinate::<Ecef>::origin() + expected_down);

        // Construct this as pose instead of just orientation.
        // This time the translation should be in there as well, so we can compare directly to nav_types output.
        let pose = unsafe {
            RigidBodyTransform::<Ecef, PlaneNed>::ecef_to_ned_at(
                &Wgs84::builder()
                    .latitude(lat)
                    .expect("latitude is in-range")
                    .longitude(long)
                    .altitude(alt)
                    .build(),
            )
        };

        let result_ned_north_in_ecef = pose.inverse_transform(point_on_north);
        assert_relative_eq!(result_ned_north_in_ecef, ned_north_in_ecef);

        let result_ned_east_in_ecef = pose.inverse_transform(point_on_east);
        assert_relative_eq!(result_ned_east_in_ecef, ned_east_in_ecef);

        let result_ned_down_in_ecef = pose.inverse_transform(point_on_down);
        assert_relative_eq!(result_ned_down_in_ecef, ned_down_in_ecef);
    }

    /// Regression test: `ecef_to_ned_at` and `ecef_to_enu_at` used to return (nearly) the identity
    /// at the positions annotated below. This was caused by nalgebra upstream issue:
    /// https://github.com/dimforge/nalgebra/issues/1512
    ///
    /// The rotation is a half turn where `(1 - sin phi)(1 + cos lambda) == 0` for NED, so at the
    /// north pole and on the antimeridian, and where `(1 + sin phi)(1 - sin lambda) == 0` for ENU,
    /// so at the south pole and on the +90 degree meridian.
    #[test]
    fn local_tangent_plane_axes_match_closed_form() {
        let positions = [
            // half turns where `Rotation3::from_matrix` stalled and returned the identity matrix
            (d(90.), d(0.)),      // NED
            (d(47.4), d(180.)),   // NED
            (d(-13.5), d(180.)),  // NED
            (d(-13.5), d(-180.)), // NED
            (d(-90.), d(30.7)),   // ENU
            (d(23.5), d(90.)),    // ENU
            (d(-47.4), d(90.)),   // ENU
            // half turns that come out right, by luck of floating point rounding
            (d(90.), d(45.7)),
            (d(-90.), d(0.)),
            (d(0.), d(180.)),
            (d(0.), d(-180.)),
            (d(45.), d(90.)),
            // ordinary positions
            (d(0.), d(0.)),
            (d(52.), d(-3.)),
            (d(47.9948211), d(7.8211606)),
            (d(-27.270950), d(143.722880)),
            (d(84.883074), d(-29.160550)),
            (d(-64.5), d(-179.9)),
        ];

        for (lat, long) in positions {
            let (phi, lambda) = (lat.get::<radian>(), long.get::<radian>());
            let (sin_phi, cos_phi) = (phi.sin(), phi.cos());
            let (sin_lambda, cos_lambda) = (lambda.sin(), lambda.cos());

            let up = vector!(
                x = m(cos_phi * cos_lambda),
                y = m(cos_phi * sin_lambda),
                z = m(sin_phi);
                in Ecef
            );
            let east = vector!(x = m(-sin_lambda), y = m(cos_lambda), z = m(0.); in Ecef);
            let north = vector!(
                x = m(-sin_phi * cos_lambda),
                y = m(-sin_phi * sin_lambda),
                z = m(cos_phi);
                in Ecef
            );

            let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(lat, long) };
            let ecef_to_enu = unsafe { Rotation::<Ecef, PlaneEnu>::ecef_to_enu_at(lat, long) };

            let axes = [
                (
                    "N",
                    ecef_to_ned.inverse_transform(Vector::<PlaneNed>::ned_north_axis()),
                    north,
                ),
                (
                    "E",
                    ecef_to_ned.inverse_transform(Vector::<PlaneNed>::ned_east_axis()),
                    east,
                ),
                (
                    "D",
                    ecef_to_ned.inverse_transform(Vector::<PlaneNed>::ned_down_axis()),
                    -up,
                ),
                (
                    "E (of ENU)",
                    ecef_to_enu.inverse_transform(Vector::<PlaneEnu>::enu_east_axis()),
                    east,
                ),
                (
                    "N (of ENU)",
                    ecef_to_enu.inverse_transform(Vector::<PlaneEnu>::enu_north_axis()),
                    north,
                ),
                (
                    "U",
                    ecef_to_enu.inverse_transform(Vector::<PlaneEnu>::enu_up_axis()),
                    up,
                ),
            ];

            for (axis, got, want) in axes {
                assert!(
                    abs_diff_eq!(got, want, epsilon = 1e-12),
                    "{axis} axis at {}/{} degrees: got {got}, want {want}",
                    lat.get::<degree>(),
                    long.get::<degree>()
                );
            }
        }
    }

    #[test]
    fn pose_serde() {
        let pose = unsafe {
            RigidBodyTransform::new(
                vector!(n = m(50.), e = m(45.), d = m(10.)),
                Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
                    .yaw(d(15.))
                    .pitch(d(0.))
                    .roll(d(1.))
                    .build(),
            )
        };

        let ser = serde_yaml::to_string(&pose).unwrap();

        let de = serde_yaml::from_str::<RigidBodyTransform<PlaneNed, PlaneFrd>>(&ser).unwrap();
        assert_eq!(pose, de);
    }

    #[test]
    fn bearing_rotation() {
        // assume forward is currently pointing east
        let ned_to_frd = unsafe {
            Rotation::<Ned, Frd>::tait_bryan_builder()
                .yaw(d(90.))
                .pitch(d(0.))
                .roll(d(0.))
                .build()
        };

        // a bearing pointing East should have an azimuth of 0° to forward
        // and since the plane has no pitch relative to horizon, elevation shouldn't change
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(90.),
                elevation: d(45.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(0.),
                elevation: d(45.)
            })
            .unwrap()
        );

        // a bearing pointing South should have an azimuth of 90° to forward
        // elevation still shouldn't change
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(180.),
                elevation: d(45.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(90.),
                elevation: d(45.)
            })
            .unwrap()
        );

        // conversely, a bearing pointing Forward should have an azimuth of 90° to North
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(0.),
                    elevation: d(45.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(90.),
                elevation: d(45.)
            })
            .unwrap()
        );

        // and one pointing backwards should have an azimuth of -90° to North
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(180.),
                    elevation: d(45.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(-90.),
                elevation: d(45.)
            })
            .unwrap()
        );

        // if the plane is pitched, elevation _does_ change
        // (we'll keep yaw 0° for now)
        let ned_to_frd = unsafe {
            Rotation::<Ned, Frd>::tait_bryan_builder()
                .yaw(d(0.))
                .pitch(d(45.))
                .roll(d(0.))
                .build()
        };

        // along the horizon should be seen as -45° compared to FR-plane
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(0.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(0.),
                elevation: d(-45.)
            })
            .unwrap()
        );

        // 45° to the horizon should be parallel to FR-plane
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(45.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(0.),
                elevation: d(0.)
            })
            .unwrap()
        );

        // and vice-versa
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(0.),
                    elevation: d(-45.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(0.)
            })
            .unwrap()
        );
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(0.),
                    elevation: d(0.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(45.)
            })
            .unwrap()
        );

        // since rotations are intrinsic, things get weird with yaw/azimuth _plus_ elevation
        // in particular, if the plane is pitched up at a yaw, or is pitched but has an observation
        // at a given azimuth, the resulting FRD observations aren't trivial to compute as bearing
        // relative to NED. one that's "easy" for humans to think about is if the yaw is 180, since
        // it just "flips" the azimuth and predictably changes the elevation, so that's what we'll
        // use in these tests. we'll continue with no roll.
        let ned_to_frd = unsafe {
            Rotation::<Ned, Frd>::tait_bryan_builder()
                .yaw(d(180.)) // pointed South
                .pitch(d(45.)) // FRD "up" 0 is NED "up" 45
                .roll(d(0.))
                .build()
        };

        // sanity-check: directly in front should match orientation of plane
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(0.),
                    elevation: d(0.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(180.),
                elevation: d(45.)
            })
            .unwrap()
        );
        // directly behind should be North and "flip" pitch
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(180.),
                    elevation: d(0.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(-45.)
            })
            .unwrap()
        );
        // and vice-versa
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(180.),
                elevation: d(45.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(0.),
                elevation: d(0.)
            })
            .unwrap()
        );
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(-45.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(180.),
                elevation: d(0.)
            })
            .unwrap()
        );

        // an observation to the left with zero elevation should be East
        // and should _also_ have zero elevation
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(-90.),
                    elevation: d(0.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(90.),
                elevation: d(0.)
            })
            .unwrap()
        );
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(90.),
                elevation: d(0.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(-90.),
                elevation: d(0.)
            })
            .unwrap()
        );

        // an observation directly below us should have our pitch but flipped, and should have an
        // azimuth of _South_ since it's _not_ aligned with NED's Z axis (which would make it get
        // set to 0).
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(0.),
                    elevation: d(-90.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(180.),
                elevation: d(-45.)
            })
            .unwrap()
        );
        // and vice-versa
        // although here we have to be forgiving with the azimuth because we end up with a bearing
        // that points straight down (-90°) in FRD, in which case the azimuth is unpredictable.
        assert_relative_eq!(
            BoundedAngle::new(
                (Bearing::<Ned>::build(Components {
                    azimuth: d(180.),
                    elevation: d(-45.)
                })
                .unwrap()
                    * ned_to_frd)
                    .elevation()
            ),
            BoundedAngle::new(d(-90.))
        );

        // now the same with roll
        // this too makes computing what's expected tricky for the human brain. so, we pick a roll
        // of 180° which essentially just flips elevation _and_ azimuth in this configuration.
        let ned_to_frd = unsafe {
            Rotation::<Ned, Frd>::tait_bryan_builder()
                .yaw(d(180.)) // pointed South
                .pitch(d(45.)) // FRD "up" 0 is NED "up" 45
                .roll(d(180.)) // upside-down
                .build()
        };

        // directly in front should still match orientation of plane
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(0.),
                    elevation: d(0.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(180.),
                elevation: d(45.)
            })
            .unwrap()
        );
        // directly behind should still be North and "flip" pitch
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(180.),
                    elevation: d(0.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(-45.)
            })
            .unwrap()
        );
        // and vice-versa
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(180.),
                elevation: d(45.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(0.),
                elevation: d(0.)
            })
            .unwrap()
        );
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(-45.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(180.),
                elevation: d(0.)
            })
            .unwrap()
        );

        // an observation to the left with zero elevation should now be West
        // and should _also_ have zero elevation
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(-90.),
                    elevation: d(0.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(-90.),
                elevation: d(0.)
            })
            .unwrap()
        );
        assert_relative_eq!(
            Bearing::<Ned>::build(Components {
                azimuth: d(-90.),
                elevation: d(0.)
            })
            .unwrap()
                * ned_to_frd,
            Bearing::<Frd>::build(Components {
                azimuth: d(-90.),
                elevation: d(0.)
            })
            .unwrap()
        );

        // an observation directly below us now _actually_ points "up" by the same amount as our
        // pitch. it also has an azimuth that is flipped (ie, North not South) since the inverse of
        // the pitch crosses the XZ plane.
        assert_relative_eq!(
            ned_to_frd
                * Bearing::<Frd>::build(Components {
                    azimuth: d(0.),
                    elevation: d(-90.)
                })
                .unwrap(),
            Bearing::<Ned>::build(Components {
                azimuth: d(0.),
                elevation: d(45.)
            })
            .unwrap()
        );
        // and vice-versa, though again we have to be forgiving about azimuth
        assert_relative_eq!(
            BoundedAngle::new(
                (Bearing::<Ned>::build(Components {
                    azimuth: d(0.),
                    elevation: d(45.)
                })
                .unwrap()
                    * ned_to_frd)
                    .elevation()
            ),
            BoundedAngle::new(d(-90.))
        );
    }

    #[rstest]
    #[case(d(47.9948211), d(7.8211606), m(1000.))]
    #[case(d(67.112282), d(19.880389), m(0.))]
    #[case(d(84.883074), d(-29.160550), m(2000.))]
    #[case(d(-27.270950), d(143.722880), m(100.))]
    fn orientation_ecef_to_enu_construction(
        #[case] lat: Angle,
        #[case] long: Angle,
        #[case] alt: Length,
    ) {
        // This test uses nav_types to check if the computations match.

        let ecef_to_enu = unsafe { Rotation::<Ecef, PlaneEnu>::ecef_to_enu_at(lat, long) };

        let location = nav_types::WGS84::from_degrees_and_meters(
            lat.get::<degree>(),
            long.get::<degree>(),
            alt.get::<meter>(),
        );
        let location_ecef = nav_types::ECEF::from(location);

        let east = nav_types::ENU::new(1., 0., 0.);
        let north = nav_types::ENU::new(0., 1., 0.);
        let up = nav_types::ENU::new(0., 0., 1.);
        let origin = nav_types::ENU::new(0., 0., 0.);

        // Get the axis points of the NED local in ECEF using nav_types.
        let enu_origin_in_ecef = location_ecef + origin;
        let enu_origin_in_ecef = Coordinate::<Ecef>::from(&enu_origin_in_ecef);

        let enu_east_in_ecef = location_ecef + east;
        let enu_east_in_ecef = Coordinate::<Ecef>::from(&enu_east_in_ecef);

        let enu_north_in_ecef = location_ecef + north;
        let enu_north_in_ecef = Coordinate::<Ecef>::from(&enu_north_in_ecef);

        let enu_up_in_ecef = location_ecef + up;
        let enu_up_in_ecef = Coordinate::<Ecef>::from(&enu_up_in_ecef);

        let result_origin = ecef_to_enu.inverse_transform(Coordinate::<PlaneEnu>::origin());

        assert_relative_eq!(Coordinate::<Ecef>::origin(), result_origin);
        assert_relative_eq!(
            ecef_to_enu.transform(Coordinate::<Ecef>::origin()),
            Coordinate::<PlaneEnu>::origin()
        );

        let point_on_east = Coordinate::<PlaneEnu>::origin() + Vector::<PlaneEnu>::enu_east_axis();
        let result_east = ecef_to_enu.inverse_transform(point_on_east);
        // nav_types does the ENU at the correct position and not the center of the earth. We remove the translation here.
        let expected_east = enu_east_in_ecef - enu_origin_in_ecef;
        assert_relative_eq!(result_east, Coordinate::<Ecef>::origin() + expected_east);

        let point_on_north =
            Coordinate::<PlaneEnu>::origin() + Vector::<PlaneEnu>::enu_north_axis();
        let result_north = ecef_to_enu.inverse_transform(point_on_north);
        // nav_types does the ENU at the correct position and not the center of the earth. We remove the translation here.
        let expected_north = enu_north_in_ecef - enu_origin_in_ecef;
        assert_relative_eq!(result_north, Coordinate::<Ecef>::origin() + expected_north);

        let point_on_up = Coordinate::<PlaneEnu>::origin() + Vector::<PlaneEnu>::enu_up_axis();
        let result_up = ecef_to_enu.inverse_transform(point_on_up);
        // nav_types does the ENU at the correct position and not the center of the earth. We remove the translation here.
        let expected_up = enu_up_in_ecef - enu_origin_in_ecef;
        assert_relative_eq!(result_up, Coordinate::<Ecef>::origin() + expected_up);

        // Construct this as pose instead of just orientation.
        // This time the translation should be in there as well, so we can compare directly to nav_types output.
        let pose = unsafe {
            RigidBodyTransform::<Ecef, PlaneEnu>::ecef_to_enu_at(
                &Wgs84::builder()
                    .latitude(lat)
                    .expect("latitude is in-range")
                    .longitude(long)
                    .altitude(alt)
                    .build(),
            )
        };

        let result_enu_east_in_ecef = pose.inverse_transform(point_on_east);
        assert_relative_eq!(result_enu_east_in_ecef, enu_east_in_ecef);

        let result_enu_north_in_ecef = pose.inverse_transform(point_on_north);
        assert_relative_eq!(result_enu_north_in_ecef, enu_north_in_ecef);

        let result_enu_up_in_ecef = pose.inverse_transform(point_on_up);
        assert_relative_eq!(result_enu_up_in_ecef, enu_up_in_ecef);
    }

    #[test]
    fn enu_ned_conversion_relationship() {
        let lat = d(52.);
        let long = d(-3.);

        let ecef_to_enu = unsafe { Rotation::<Ecef, PlaneEnu>::ecef_to_enu_at(lat, long) };
        let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(lat, long) };

        let enu_point = coordinate!(e = m(10.), n = m(20.), u = m(5.); in PlaneEnu);
        let ned_point = coordinate!(n = m(20.), e = m(10.), d = m(-5.); in PlaneNed);

        let enu_in_ecef = ecef_to_enu.inverse_transform(enu_point);
        let ned_in_ecef = ecef_to_ned.inverse_transform(ned_point);

        assert_relative_eq!(enu_in_ecef, ned_in_ecef);
    }

    #[test]
    fn enu_pose_serde() {
        // Test serialization/deserialization of ENU poses
        let pose = unsafe {
            RigidBodyTransform::new(
                vector!(e = m(50.), n = m(45.), u = m(10.)),
                Rotation::<PlaneEnu, PlaneFrd>::tait_bryan_builder()
                    .yaw(d(15.))
                    .pitch(d(0.))
                    .roll(d(1.))
                    .build(),
            )
        };

        let ser = serde_yaml::to_string(&pose).unwrap();
        let de = serde_yaml::from_str::<RigidBodyTransform<PlaneEnu, PlaneFrd>>(&ser).unwrap();
        assert_eq!(pose, de);
    }

    #[test]
    fn bearing_rotation_enu_to_frd() {
        // assume forward is pointing North
        let enu_to_frd_pointing_north_rolled_upright = unsafe {
            Rotation::<Enu, Frd>::tait_bryan_builder()
                .yaw(d(90.))
                .pitch(d(0.))
                .roll(d(180.))
                .build()
        };

        // a bearing pointing North
        assert_relative_eq!(
            Bearing::<Enu>::build(Components {
                azimuth: d(0.),
                elevation: d(0.)
            })
            .unwrap()
                * enu_to_frd_pointing_north_rolled_upright,
            Bearing::<Frd>::build(Components {
                azimuth: d(0.),
                elevation: d(0.)
            })
            .unwrap()
        );

        // a bearing pointing 3° off East
        assert_relative_eq!(
            Bearing::<Enu>::build(Components {
                azimuth: d(93.),
                elevation: d(0.)
            })
            .unwrap()
                * enu_to_frd_pointing_north_rolled_upright,
            Bearing::<Frd>::build(Components {
                azimuth: d(93.),
                elevation: d(0.)
            })
            .unwrap()
        );

        // assume forward is pointing West
        let enu_to_frd_pointing_west_rolled_upright = unsafe {
            Rotation::<Enu, Frd>::tait_bryan_builder()
                .yaw(d(180.)) // FRD X must rotate 180° to point West in ENU
                .pitch(d(0.))
                .roll(d(180.))
                .build()
        };

        // a bearing pointing West and Up
        assert_relative_eq!(
            Bearing::<Enu>::build(Components {
                azimuth: d(270.),
                elevation: d(30.)
            })
            .unwrap()
                * enu_to_frd_pointing_west_rolled_upright,
            Bearing::<Frd>::build(Components {
                azimuth: d(0.),
                elevation: d(30.)
            })
            .unwrap()
        );

        // a bearing pointing South and Down
        assert_relative_eq!(
            Bearing::<Enu>::build(Components {
                azimuth: d(180.),
                elevation: d(-62.)
            })
            .unwrap()
                * enu_to_frd_pointing_west_rolled_upright,
            Bearing::<Frd>::build(Components {
                azimuth: d(-90.),
                elevation: d(-62.)
            })
            .unwrap()
        );

        // assume forward is pointing North East at a 30° elevation
        let enu_to_frd_pointing_north_east_and_up_rolled_upright = unsafe {
            Rotation::<Enu, Frd>::tait_bryan_builder()
                .yaw(d(45.))
                .pitch(d(-30.)) // rotating FRD to point up
                .roll(d(180.))
                .build()
        };

        // a bearing pointing North East and Down, slightly off from the FRD
        assert_relative_eq!(
            Bearing::<Enu>::build(Components {
                azimuth: d(46.),
                elevation: d(-10.)
            })
            .unwrap()
                * enu_to_frd_pointing_north_east_and_up_rolled_upright,
            Bearing::<Frd>::build(Components {
                azimuth: d(1.2855),
                elevation: d(-39.9944)
            })
            .unwrap(),
            epsilon = 0.0001_f64.to_radians() // FRD bearing is approximate
        );

        // assume forward is pointing North
        let enu_to_frd_pointing_north_inverted = unsafe {
            Rotation::<Enu, Frd>::tait_bryan_builder()
                .yaw(d(90.))
                .pitch(d(0.))
                .roll(d(0.))
                .build()
        };

        // a bearing pointing 3° off East, a roll of 0° in ENU means the frame is "upside down" compared to FRD.
        assert_relative_eq!(
            Bearing::<Enu>::build(Components {
                azimuth: d(93.),
                elevation: d(0.)
            })
            .unwrap()
                * enu_to_frd_pointing_north_inverted,
            Bearing::<Frd>::build(Components {
                azimuth: d(267.),
                elevation: d(0.)
            })
            .unwrap()
        );

        // assume forward is pointing North East at a 30° elevation but inverted
        let enu_to_frd_pointing_north_east_and_inverted = unsafe {
            Rotation::<Enu, Frd>::tait_bryan_builder()
                .yaw(d(45.))
                .pitch(d(-30.)) // rotating FRD to point up
                .roll(d(0.))
                .build()
        };

        // a bearing pointing North East and Down, a roll of 0° in ENU means the frame is "upside down" compared to FRD.
        assert_relative_eq!(
            Bearing::<Enu>::build(Components {
                azimuth: d(45.),
                elevation: d(-10.)
            })
            .unwrap()
                * enu_to_frd_pointing_north_east_and_inverted,
            Bearing::<Frd>::build(Components {
                azimuth: d(0.),
                elevation: d(40.)
            })
            .unwrap()
        );
    }

    #[test]
    fn enu_to_ned_equivalent_gives_same_rotation() {
        let lat = d(52.);
        let lon = d(-3.);

        // Check quaternion equality of chained rotation
        let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(lat, lon) };
        let ecef_to_enu = unsafe { Rotation::<Ecef, PlaneEnu>::ecef_to_enu_at(lat, lon) };
        let ecef_to_ned_via_enu = unsafe { ecef_to_enu.into_ned_equivalent::<PlaneNed>() };
        assert_relative_eq!(
            ecef_to_ned_via_enu.inner,
            ecef_to_ned.inner,
            epsilon = 1e-10
        );

        // Check a single coordinate in chained rotation
        let enu_coord_actual = coordinate!(e = m(4.), n = m(7.), u = m(1.); in PlaneEnu);
        let ned_coord_expected = coordinate!(n = m(7.), e = m(4.), d = m(-1.); in PlaneNed);
        let ned_coord_actual =
            ecef_to_ned_via_enu.transform(ecef_to_enu.inverse_transform(enu_coord_actual));
        assert_relative_eq!(ned_coord_actual, ned_coord_expected);

        // Check round trip
        let enu_round_trip = unsafe { ecef_to_ned_via_enu.into_enu_equivalent::<PlaneEnu>() };
        assert_relative_eq!(enu_round_trip.inner, ecef_to_enu.inner, epsilon = 1e-10);
    }

    #[test]
    fn ned_to_enu_equivalent_gives_same_rotation() {
        let lat = d(47.);
        let lon = d(26.);

        // Check quaternion equality
        let ecef_to_enu = unsafe { Rotation::<Ecef, PlaneEnu>::ecef_to_enu_at(lat, lon) };
        let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(lat, lon) };
        let ecef_to_enu_via_ned = unsafe { ecef_to_ned.into_enu_equivalent::<PlaneEnu>() };
        assert_relative_eq!(
            ecef_to_enu_via_ned.inner,
            ecef_to_enu.inner,
            epsilon = 1e-10
        );

        // Check a single coordinate in chained rotation
        let ned_coord_actual = coordinate!(n = m(18.), e = m(-2.), d = m(5.); in PlaneNed);
        let enu_coord_expected = coordinate!(e = m(-2.), n = m(18.), u = m(-5.); in PlaneEnu);
        let enu_coord_actual =
            ecef_to_enu_via_ned.transform(ecef_to_ned.inverse_transform(ned_coord_actual));
        assert_relative_eq!(enu_coord_actual, enu_coord_expected);

        // Check round trip
        let ned_round_trip = unsafe { ecef_to_enu_via_ned.into_ned_equivalent::<PlaneNed>() };
        assert_relative_eq!(ned_round_trip.inner, ecef_to_ned.inner, epsilon = 1e-10);
    }

    #[test]
    fn tait_bryan_builder_works_for_rotation() {
        // Test that the builder produces the same result as direct construction
        let yaw = d(90.);
        let pitch = d(45.);
        let roll = d(30.);

        #[allow(deprecated)]
        let rotation_direct =
            unsafe { Rotation::<PlaneNed, PlaneFrd>::from_tait_bryan_angles(yaw, pitch, roll) };

        let rotation_builder = unsafe {
            Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
                .yaw(yaw)
                .pitch(pitch)
                .roll(roll)
                .build()
        };

        assert_relative_eq!(rotation_direct.inner, rotation_builder.inner);
    }

    #[test]
    fn tait_bryan_builder_works_for_orientation() {
        use crate::engineering::Orientation;

        // Test that the builder produces the same result as direct construction
        let yaw = d(45.);
        let pitch = d(-30.);
        let roll = d(15.);

        #[allow(deprecated)]
        let orientation_direct = Orientation::<PlaneNed>::from_tait_bryan_angles(yaw, pitch, roll);

        let orientation_builder = Orientation::<PlaneNed>::tait_bryan_builder()
            .yaw(yaw)
            .pitch(pitch)
            .roll(roll)
            .build();

        assert_relative_eq!(
            orientation_direct.inner.inner,
            orientation_builder.inner.inner
        );
    }

    /// Test that the builder correctly compiles for valid usage
    #[test]
    fn tait_bryan_builder_enforces_order() {
        let builder = Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder();

        // Can call yaw first
        let builder = builder.yaw(d(10.));

        // Can call pitch after yaw
        let builder = builder.pitch(d(20.));

        // Can call roll after pitch
        let builder = builder.roll(d(30.));

        // Can call build after roll
        let _rotation = unsafe { builder.build() };

        // There are compile_fail tests that check that other orders will not work
    }

    #[test]
    fn tait_bryan_builder_debug() {
        // Test Debug shows only set fields per state
        let builder_needs_yaw = Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder();
        let debug_str = format!("{builder_needs_yaw:?}");
        assert!(debug_str.contains("TaitBryanBuilder<NeedsYaw>"));
        assert!(!debug_str.contains("yaw"));
        assert!(!debug_str.contains("pitch"));
        assert!(!debug_str.contains("roll"));

        let builder_after_yaw = builder_needs_yaw.yaw(d(90.));
        let debug_str = format!("{builder_after_yaw:?}");
        assert!(debug_str.contains("TaitBryanBuilder<NeedsPitch>"));
        assert!(debug_str.contains("yaw"));
        assert!(!debug_str.contains("pitch"));
        assert!(!debug_str.contains("roll"));

        let builder_after_pitch = builder_after_yaw.pitch(d(30.));
        let debug_str = format!("{builder_after_pitch:?}");
        assert!(debug_str.contains("TaitBryanBuilder<NeedsRoll>"));
        assert!(debug_str.contains("yaw"));
        assert!(debug_str.contains("pitch"));
        assert!(!debug_str.contains("roll"));

        let builder_complete = builder_after_pitch.roll(d(15.));
        let debug_str = format!("{builder_complete:?}");
        assert!(debug_str.contains("TaitBryanBuilder<Complete>"));
        assert!(debug_str.contains("yaw"));
        assert!(debug_str.contains("pitch"));
        assert!(debug_str.contains("roll"));
    }

    #[test]
    fn rotation_quaternion_identity() {
        let identity =
            unsafe { Rotation::<PlaneNed, PlaneFrd>::from_quaternion(1.0, 0.0, 0.0, 0.0) };
        let expected = unsafe { Rotation::<PlaneNed, PlaneFrd>::identity() };
        assert_relative_eq!(identity, expected);
    }

    #[test]
    fn rotation_quaternion_normalization() {
        let from_unit =
            unsafe { Rotation::<PlaneNed, PlaneFrd>::from_quaternion(1.0, 0.0, 0.0, 0.0) };
        let from_scaled =
            unsafe { Rotation::<PlaneNed, PlaneFrd>::from_quaternion(5.0, 0.0, 0.0, 0.0) };
        assert_relative_eq!(from_unit, from_scaled);
    }

    #[test]
    fn rotation_quaternion_transform_equivalence() {
        let yaw = d(90.);
        let pitch = d(45.);
        let roll = d(5.);

        let from_angles = unsafe {
            Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
                .yaw(yaw)
                .pitch(pitch)
                .roll(roll)
                .build()
        };

        let (w, i, j, k) = from_angles.to_quaternion();
        let from_quat = unsafe { Rotation::<PlaneNed, PlaneFrd>::from_quaternion(w, i, j, k) };

        let point = coordinate!(n = m(100.), e = m(50.), d = m(25.); in PlaneNed);

        assert_relative_eq!(from_angles.transform(point), from_quat.transform(point),);
    }

    #[test]
    fn manual_quaternion_construction_compound_rotate() {
        // Create a rotation from the unit quaternion (1/2, 1/2, 1/2, 1/2), which cyclically maps
        // the (1,0,0), (0,1,0), (0,0,1) vectors to (0,1,0), (0,0,1), and (1,0,0), respectively.
        let rotation = unsafe { Rotation::<Ecef, Ecef>::from_quaternion(0.5, 0.5, 0.5, 0.5) };

        let a = coordinate!(x = m(1.0), y = m(0.0), z = m(0.0); in Ecef);
        let b = coordinate!(x = m(0.0), y = m(1.0), z = m(0.0); in Ecef);
        let c = coordinate!(x = m(0.0), y = m(0.0), z = m(1.0); in Ecef);

        let a_rot = rotation.transform(a);
        let b_rot = rotation.transform(b);
        let c_rot = rotation.transform(c);

        assert_relative_eq!(a_rot, b);
        assert_relative_eq!(b_rot, c);
        assert_relative_eq!(c_rot, a);
    }

    #[rstest]
    #[case((1.0, 0.0, 0.0, 0.0), (d(0.0), d(0.0), d(0.0)))]
    #[case((0.0, 1.0, 0.0, 0.0), (d(0.0), d(0.0), d(180.0)))]
    #[case((0.0, 0.0, 1.0, 0.0), (d(0.0), d(180.0), d(0.0)))]
    #[case((0.0, 0.0, 0.0, 1.0), (d(180.0), d(0.0), d(0.0)))]
    #[case((std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2, 0.0, 0.0), (d(0.0), d(0.0), d(90.0)))]
    #[case((std::f64::consts::FRAC_1_SQRT_2, 0.0, std::f64::consts::FRAC_1_SQRT_2, 0.0), (d(0.0), d(90.0), d(0.0)))]
    #[case((std::f64::consts::FRAC_1_SQRT_2, 0.0, 0.0, std::f64::consts::FRAC_1_SQRT_2), (d(90.0), d(0.0), d(0.0)))]
    #[case((-std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2, 0.0, 0.0), (d(0.0), d(0.0), d(-90.0)))]
    #[case((-std::f64::consts::FRAC_1_SQRT_2, 0.0, std::f64::consts::FRAC_1_SQRT_2, 0.0), (d(0.0), d(-90.0), d(0.0)))]
    #[case((-std::f64::consts::FRAC_1_SQRT_2, 0.0, 0.0, std::f64::consts::FRAC_1_SQRT_2), (d(-90.0), d(0.0), d(0.0)))]
    /// Checks that the parameters are handled in the correct order.
    ///
    /// We're rotating in a right-handed cartesian coordinate system.
    /// Tests 2-4 rotate by 180° around the x, y, and z axes.
    /// Tests 5-7 rotate by 90° around these axes, tests 8-10 by -90° around these axes.
    ///
    /// We provide the quaternions and the expected rotations as Tait-Bryan angles (in
    /// yaw-pitch-roll order).
    /// To verify that the rotations are indeed correct we map the three basis vectors (1, 0, 0),
    /// (0, 1, 0), and (0, 0, 1) and having them mapped by the quaternion and the equivalent
    /// rotation given by Tait-Bryan angles.
    fn manual_quaternion_construction(
        #[case] q: (f64, f64, f64, f64),
        #[case] ypr: (Angle, Angle, Angle),
    ) {
        let q_rotation = unsafe { Rotation::<Ecef, Ecef>::from_quaternion(q.0, q.1, q.2, q.3) };
        // Negate the angles, as the rotation is a rotation _of_ the transformed vector _in_ the
        // rotated system, see the `from_tait_bryan_angles` documentation for details.
        let ypr_rotation = unsafe {
            Rotation::<Ecef, Ecef>::tait_bryan_builder()
                .yaw(-ypr.0)
                .pitch(-ypr.1)
                .roll(-ypr.2)
                .build()
        };

        let x = coordinate!(x = m(1.0), y = m(0.0), z = m(0.0); in Ecef);
        let y = coordinate!(x = m(0.0), y = m(1.0), z = m(0.0); in Ecef);
        let z = coordinate!(x = m(0.0), y = m(0.0), z = m(1.0); in Ecef);

        assert_relative_eq!(q_rotation.transform(x), ypr_rotation.transform(x));
        assert_relative_eq!(q_rotation.transform(y), ypr_rotation.transform(y));
        assert_relative_eq!(q_rotation.transform(z), ypr_rotation.transform(z));
    }

    #[test]
    fn rotation_and_then_rotation() {
        let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(d(52.), d(-3.)) };
        let ned_to_frd = unsafe {
            Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
                .yaw(d(90.))
                .pitch(d(45.))
                .roll(d(0.))
                .build()
        };

        let ecef_to_frd_mul = ecef_to_ned * ned_to_frd;
        let ecef_to_frd_and_then = ecef_to_ned.and_then(ned_to_frd);

        let point = coordinate!(x = m(100.), y = m(200.), z = m(300.); in Ecef);
        assert_relative_eq!(
            ecef_to_frd_mul.transform(point),
            ecef_to_frd_and_then.transform(point),
        );
    }

    #[test]
    fn rotation_and_then_rigid_body_transform() {
        let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(d(52.), d(-3.)) };
        let ned_to_frd = unsafe {
            RigidBodyTransform::<PlaneNed, PlaneFrd>::new(
                vector!(n = m(10.), e = m(20.), d = m(5.)),
                Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
                    .yaw(d(90.))
                    .pitch(d(45.))
                    .roll(d(0.))
                    .build(),
            )
        };

        let ecef_to_frd = ecef_to_ned.and_then(ned_to_frd);

        // Verify it produces the same result as doing the transforms step by step.
        let point = coordinate!(x = m(100.), y = m(200.), z = m(300.); in Ecef);
        let via_chain = ecef_to_frd.transform(point);
        let via_steps = ned_to_frd.transform(ecef_to_ned.transform(point));
        assert_relative_eq!(via_chain, via_steps);
    }

    #[test]
    fn rotation_mul_rigid_body_transform() {
        let ecef_to_ned = unsafe { Rotation::<Ecef, PlaneNed>::ecef_to_ned_at(d(52.), d(-3.)) };
        let ned_to_frd = unsafe {
            RigidBodyTransform::<PlaneNed, PlaneFrd>::new(
                vector!(n = m(10.), e = m(20.), d = m(5.)),
                Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
                    .yaw(d(90.))
                    .pitch(d(45.))
                    .roll(d(0.))
                    .build(),
            )
        };

        let ecef_to_frd = ecef_to_ned * ned_to_frd;

        // The inverse should round-trip.
        let point = coordinate!(x = m(100.), y = m(200.), z = m(300.); in Ecef);
        let in_frd = ecef_to_frd.transform(point);
        let back = ecef_to_frd.inverse_transform(in_frd);
        assert_relative_eq!(point, back);
    }

    #[test]
    fn velocity_acceleration_vector_multiplication_works() {
        use crate::vector;
        use crate::vector::{AccelerationVector, VelocityVector};
        use uom::si::acceleration::meter_per_second_squared;
        use uom::si::f64::{Acceleration, Velocity};
        use uom::si::velocity::meter_per_second;

        let rotation = unsafe {
            Rotation::<PlaneFrd, SensorFrd>::tait_bryan_builder()
                .yaw(d(90.))
                .pitch(d(0.))
                .roll(d(0.))
                .build()
        };
        let transform = unsafe {
            RigidBodyTransform::new(
                vector!(f = m(10.), r = m(0.), d = m(0.); in PlaneFrd),
                rotation,
            )
        };

        // Velocity: 5 m/s forward in PlaneFrd should become 5 m/s right in SensorFrd
        // after a 90-degree yaw rotation.
        let vel: VelocityVector<PlaneFrd> = vector!(
            f = Velocity::new::<meter_per_second>(5.0),
            r = Velocity::new::<meter_per_second>(0.0),
            d = Velocity::new::<meter_per_second>(0.0);
            in PlaneFrd
        );
        let acc: AccelerationVector<PlaneFrd> = vector!(
            f = Acceleration::new::<meter_per_second_squared>(3.0),
            r = Acceleration::new::<meter_per_second_squared>(0.0),
            d = Acceleration::new::<meter_per_second_squared>(0.0);
            in PlaneFrd
        );

        // Apply rotation and transform to velocity vector
        let vel_rotated: VelocityVector<SensorFrd> = vel * rotation;
        let vel_transformed: VelocityVector<SensorFrd> = vel * transform;
        let expected_vel: VelocityVector<SensorFrd> = vector!(
            f = Velocity::new::<meter_per_second>(0.0),
            r = Velocity::new::<meter_per_second>(-5.0),
            d = Velocity::new::<meter_per_second>(0.0);
            in SensorFrd
        );
        assert_relative_eq!(vel_rotated, expected_vel);
        assert_relative_eq!(vel_transformed, expected_vel);

        // Multiplying from the left, ie reversing the previous operation
        let vel_rev_rotated: VelocityVector<PlaneFrd> = rotation * expected_vel;
        let vel_rev_transformed: VelocityVector<PlaneFrd> = transform * expected_vel;
        assert_relative_eq!(vel_rev_rotated, vel);
        assert_relative_eq!(vel_rev_transformed, vel);

        // Apply rotation and transform to acceleration vector
        let acc_rotated: AccelerationVector<SensorFrd> = acc * rotation;
        let acc_transformed: AccelerationVector<SensorFrd> = acc * transform;
        let expected_acc: AccelerationVector<SensorFrd> = vector!(
            f = Acceleration::new::<meter_per_second_squared>(0.0),
            r = Acceleration::new::<meter_per_second_squared>(-3.0),
            d = Acceleration::new::<meter_per_second_squared>(0.0);
            in SensorFrd
        );
        assert_relative_eq!(acc_rotated, expected_acc);
        assert_relative_eq!(acc_transformed, expected_acc);

        // Multiplying from the left, ie reversing the previous operation
        let acc_rev_rotated: AccelerationVector<PlaneFrd> = rotation * expected_acc;
        let acc_rev_transformed: AccelerationVector<PlaneFrd> = transform * expected_acc;
        assert_relative_eq!(acc_rev_rotated, acc);
        assert_relative_eq!(acc_rev_transformed, acc);
    }

    fn quaternion(w: f64, i: f64, j: f64, k: f64) -> Rotation<PlaneNed, PlaneFrd> {
        unsafe { Rotation::from_quaternion(w, i, j, k) }
    }

    #[test]
    fn a_quaternion_and_its_negation_are_one_rotation() {
        let (q, minus_q) = (quaternion(0.8, 0.6, 0., 0.), quaternion(-0.8, -0.6, 0., 0.));
        assert_eq!(q, minus_q);
        assert_abs_diff_eq!(q, minus_q);
        assert_relative_eq!(q, minus_q);
        assert_relative_eq!(q.nlerp(&minus_q, 0.5), q);
    }

    #[test]
    fn from_quaternion_takes_a_quaternion_of_any_scale() {
        let unit = quaternion(0.8, 0.6, 0., 0.);
        assert_relative_eq!(quaternion(0.8e200, 0.6e200, 0., 0.), unit);
        assert_relative_eq!(quaternion(0.8e-200, 0.6e-200, 0., 0.), unit);
    }

    #[test]
    fn from_quaternion_of_a_nan_is_a_nan_rotation() {
        let (w, i, j, k) = quaternion(f64::NAN, 0., 0., 0.).to_quaternion();
        assert!([w, i, j, k].iter().all(|c| c.is_nan()));
    }

    #[test]
    fn try_from_quaternion_rejects_a_zero_or_non_finite_quaternion() {
        for q in [[0.; 4], [f64::NAN, 0., 0., 0.], [f64::INFINITY, 0., 0., 0.]] {
            let rotation = unsafe {
                Rotation::<PlaneNed, PlaneFrd>::try_from_quaternion(q[0], q[1], q[2], q[3])
            };
            assert!(rotation.is_none(), "{q:?}");
        }
    }

    #[cfg(feature = "serde")]
    #[test]
    fn deserialize_keeps_a_unit_quaternion() {
        let rotation = unsafe {
            Rotation::<PlaneNed, PlaneFrd>::tait_bryan_builder()
                .yaw(d(30.))
                .pitch(d(20.))
                .roll(d(10.))
                .build()
        };
        let yaml = serde_yaml::to_string(&rotation).unwrap();
        let back: Rotation<PlaneNed, PlaneFrd> = serde_yaml::from_str(&yaml).unwrap();
        assert_eq!(back.to_quaternion(), rotation.to_quaternion());
    }

    #[cfg(feature = "serde")]
    #[test]
    fn deserialize_normalises_a_quaternion() {
        let rotation: Rotation<PlaneNed, PlaneFrd> = serde_yaml::from_str("[0, 0, 0, 2]").unwrap();
        assert_relative_eq!(rotation, quaternion(1., 0., 0., 0.));

        let yaml = "rotation: [0, 0, 0, 2]\ntranslation: [0, 0, 0]";
        let transform: RigidBodyTransform<PlaneNed, PlaneFrd> = serde_yaml::from_str(yaml).unwrap();
        let point = coordinate!(n = m(1.), e = m(2.), d = m(3.); in PlaneNed);
        assert_relative_eq!(
            transform.transform(point),
            coordinate!(f = m(1.), r = m(2.), d = m(3.); in PlaneFrd)
        );
    }

    #[cfg(feature = "serde")]
    #[test]
    fn deserialize_rejects_a_zero_quaternion() {
        assert!(serde_yaml::from_str::<Rotation<PlaneNed, PlaneFrd>>("[0, 0, 0, 0]").is_err());
        let yaml = "rotation: [0, 0, 0, 0]\ntranslation: [0, 0, 0]";
        assert!(serde_yaml::from_str::<RigidBodyTransform<PlaneNed, PlaneFrd>>(yaml).is_err());
    }

    fn rotation_vector(v: [f64; 3]) -> Rotation<PlaneNed, PlaneFrd> {
        unsafe { Rotation::from_rotation_vector(v) }
    }

    #[test]
    fn a_rotation_vector_round_trips() {
        for v in [[0.1, -0.2, 0.3], [1e-18, 0., 0.], [0.; 3]] {
            let back = Vector3::from(rotation_vector(v).to_rotation_vector());
            assert_relative_eq!(back, Vector3::from(v), epsilon = 0., max_relative = 1e-15);
        }
    }

    #[test]
    fn a_rotation_vector_past_pi_is_the_shorter_way_round() {
        let v = rotation_vector([1.5 * core::f64::consts::PI, 0., 0.]).to_rotation_vector();
        assert_relative_eq!(v[0], -0.5 * core::f64::consts::PI);
    }

    #[test]
    fn a_nan_rotation_has_a_nan_rotation_vector() {
        let v = rotation_vector([f64::NAN, 0., 0.]).to_rotation_vector();
        assert!(v.iter().all(|c| c.is_nan()), "{v:?}");
    }

    #[test]
    fn a_rotation_vector_is_the_log_of_its_quaternion() {
        let (s, c) = (0.25_f64.sin(), 0.25_f64.cos());
        assert_relative_eq!(rotation_vector([0., 0., 0.5]), quaternion(c, 0., 0., s));
    }
}
