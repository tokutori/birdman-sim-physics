use crate::dynamics::{AircraftModel, DynamicsError, FlightState};
use crate::launch::map_math_error;
use crate::math::{BodyVector, NedPoint, NedVector, UnitQuaternion};

/// Core-derived telemetry at the composite center of mass.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(verus_only, vstd::prelude::verus_verify)]
pub struct FlightTelemetry {
    /// Composite-center position in local NED metres.
    pub composite_cg_position_ned_m: NedPoint,
    /// Composite-center altitude above the still-water plane in m.
    pub altitude_m: f64,
    /// Three-dimensional air-relative speed norm in m/s.
    pub airspeed_mps: f64,
    /// Three-dimensional ground-relative speed norm in m/s.
    pub groundspeed_mps: f64,
    /// Ambient wind velocity sampled at the composite center in NED axes.
    pub wind_velocity_ned_mps: NedVector,
    /// Composite-center angle of attack, or `None` at zero airspeed.
    pub angle_of_attack_rad: Option<f64>,
    /// Composite-center sideslip angle, or `None` at zero airspeed.
    pub sideslip_angle_rad: Option<f64>,
    /// Body roll angle in rad.
    pub roll_rad: f64,
    /// Body pitch angle in rad.
    pub pitch_rad: f64,
    /// Body heading angle in rad.
    pub heading_rad: f64,
}

/// Failure while deriving telemetry from a validated flight state.
#[cfg_attr(verus_only, vstd::prelude::verus_verify)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightTelemetryError {
    /// Composite-center kinematics could not be calculated.
    Dynamics(DynamicsError),
    /// The ambient wind field could not be sampled at the telemetry observation point.
    Wind(crate::wind_field::WindError),
}

impl core::fmt::Display for FlightTelemetryError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Dynamics(_) => f.write_str("composite-center kinematics"),
            Self::Wind(_) => f.write_str("telemetry wind"),
        }
    }
}

impl core::error::Error for FlightTelemetryError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Dynamics(cause) => Some(cause),
            Self::Wind(cause) => Some(cause),
        }
    }
}

pub(crate) fn derive_flight_telemetry(
    aircraft: &AircraftModel,
    state: FlightState,
    wind_at: impl FnOnce(NedPoint) -> Result<NedVector, crate::wind_field::WindError>,
) -> Result<FlightTelemetry, FlightTelemetryError> {
    derive_flight_telemetry_with_velocity(aircraft, state, wind_at).map(|(telemetry, _)| telemetry)
}

pub(crate) fn derive_flight_telemetry_with_velocity(
    aircraft: &AircraftModel,
    state: FlightState,
    wind_at: impl FnOnce(NedPoint) -> Result<NedVector, crate::wind_field::WindError>,
) -> Result<(FlightTelemetry, NedVector), FlightTelemetryError> {
    let mass_fraction =
        aircraft.pilot_mass_kg() / (aircraft.airframe_mass_kg() + aircraft.pilot_mass_kg());
    let offset_body = aircraft
        .composite_center_of_mass(state.pilot_position_m())
        .map_err(FlightTelemetryError::Dynamics)?;
    let position_ned = state
        .datum_position_ned()
        .translated(
            state
                .attitude_body_to_ned()
                .body_to_ned(offset_body)
                .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?,
        )
        .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?;
    let rotational_velocity = state
        .angular_velocity_body()
        .cross(offset_body)
        .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?;
    let relative_velocity =
        BodyVector::try_new(mass_fraction * state.pilot_velocity_mps(), 0.0, 0.0)
            .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?;
    let cg_velocity_body = rotational_velocity
        .plus(relative_velocity)
        .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?;
    let cg_velocity_ned = state
        .datum_velocity_ned()
        .plus(
            state
                .attitude_body_to_ned()
                .body_to_ned(cg_velocity_body)
                .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?,
        )
        .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?;
    let wind = wind_at(position_ned).map_err(FlightTelemetryError::Wind)?;
    let air_velocity_body = state
        .attitude_body_to_ned()
        .ned_to_body(
            cg_velocity_ned
                .minus(wind)
                .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?,
        )
        .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?;
    let [u, v, w] = air_velocity_body.components();
    let airspeed = air_velocity_body
        .norm()
        .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?;
    let (angles, _) = flight_euler_angles(state.attitude_body_to_ned());
    Ok((
        FlightTelemetry {
            composite_cg_position_ned_m: position_ned,
            altitude_m: -position_ned.components()[2],
            airspeed_mps: airspeed,
            groundspeed_mps: cg_velocity_ned
                .norm()
                .map_err(|error| FlightTelemetryError::Dynamics(map_math_error(error)))?,
            wind_velocity_ned_mps: wind,
            angle_of_attack_rad: (airspeed > 0.0).then(|| libm::atan2(w, u)),
            sideslip_angle_rad: (airspeed > 0.0)
                .then(|| libm::asin((v / airspeed).clamp(-1.0, 1.0))),
            roll_rad: angles[0],
            pitch_rad: angles[1],
            heading_rad: angles[2],
        },
        cg_velocity_ned,
    ))
}

/// Canonical 321 Euler decomposition shared by telemetry and scalar attitude control.
pub fn flight_euler_angles(attitude: UnitQuaternion) -> ([f64; 3], bool) {
    let [qw, qx, qy, qz] = attitude.components();
    let sine_pitch = (2.0 * (qw * qy - qz * qx)).clamp(-1.0, 1.0);
    let roll_y = 2.0 * (qw * qx + qy * qz);
    let roll_x = 1.0 - 2.0 * (qx * qx + qy * qy);
    let heading_y = 2.0 * (qw * qz + qx * qy);
    let heading_x = 1.0 - 2.0 * (qy * qy + qz * qz);
    (
        [
            libm::atan2(roll_y, roll_x),
            libm::asin(sine_pitch),
            libm::atan2(heading_y, heading_x),
        ],
        sine_pitch.abs() != 1.0
            && (roll_y != 0.0 || roll_x != 0.0)
            && (heading_y != 0.0 || heading_x != 0.0),
    )
}

#[cfg(test)]
mod tests {
    use super::derive_flight_telemetry;
    use crate::dynamics::{AircraftModel, FlightState};
    use crate::launch::{CompositeCgLaunchConditions, flight_state_from_composite_cg_launch};
    use crate::math::{BodyVector, InertiaTensor, NedPoint, NedVector, UnitQuaternion};

    fn aircraft() -> AircraftModel {
        AircraftModel::try_new(
            10.0,
            InertiaTensor::diagonal(2.0, 3.0, 4.0).unwrap(),
            1.0,
            -0.2,
            -0.5,
            0.5,
            1.0,
            2.0,
            [0.0; 3],
            [crate::TailActuatorLimits::try_new([-0.2, 0.2], 1.0).unwrap(); 2],
        )
        .unwrap()
    }

    fn composite_cg_position(aircraft: &AircraftModel, state: FlightState) -> NedPoint {
        let mass_fraction =
            aircraft.pilot_mass_kg() / (aircraft.airframe_mass_kg() + aircraft.pilot_mass_kg());
        let offset_body = BodyVector::try_new(
            mass_fraction * state.pilot_position_m(),
            0.0,
            mass_fraction * aircraft.pilot_vertical_offset_m(),
        )
        .unwrap();
        state
            .datum_position_ned()
            .translated(
                state
                    .attitude_body_to_ned()
                    .body_to_ned(offset_body)
                    .unwrap(),
            )
            .unwrap()
    }

    #[test]
    fn telemetry_reports_composite_cg_altitude_and_three_dimensional_speeds() {
        let aircraft = aircraft();
        let state = flight_state_from_composite_cg_launch(
            &aircraft,
            CompositeCgLaunchConditions::try_new(
                NedPoint::try_new(0.0, 0.0, -10.0).unwrap(),
                NedVector::try_new(10.0, 0.0, 0.0).unwrap(),
                UnitQuaternion::IDENTITY,
                BodyVector::zero(),
                0.0,
                0.0,
            )
            .unwrap(),
        )
        .unwrap();
        let telemetry =
            derive_flight_telemetry(&aircraft, state, |_| Ok(NedVector::zero())).unwrap();

        assert!((telemetry.altitude_m - 10.0).abs() < 1.0e-12);
        assert_eq!(
            telemetry.composite_cg_position_ned_m,
            composite_cg_position(&aircraft, state)
        );
        assert!((telemetry.groundspeed_mps - 10.0).abs() < 1.0e-12);
        assert!((telemetry.airspeed_mps - 10.0).abs() < 1.0e-12);
        assert_eq!(telemetry.angle_of_attack_rad, Some(0.0));
        assert_eq!(telemetry.sideslip_angle_rad, Some(0.0));
        assert_eq!(telemetry.wind_velocity_ned_mps.components(), [0.0; 3]);
        assert_eq!(
            [
                telemetry.roll_rad,
                telemetry.pitch_rad,
                telemetry.heading_rad
            ],
            [0.0; 3]
        );
    }

    #[test]
    fn telemetry_subtracts_local_wind_from_composite_ground_velocity() {
        let aircraft = aircraft();
        let state = flight_state_from_composite_cg_launch(
            &aircraft,
            CompositeCgLaunchConditions::try_new(
                NedPoint::try_new(0.0, 0.0, -10.0).unwrap(),
                NedVector::try_new(10.0, 0.0, 0.0).unwrap(),
                UnitQuaternion::IDENTITY,
                BodyVector::zero(),
                0.0,
                0.0,
            )
            .unwrap(),
        )
        .unwrap();
        let telemetry = derive_flight_telemetry(&aircraft, state, |_| {
            Ok(NedVector::try_new(2.0, 0.0, 0.0).unwrap())
        })
        .unwrap();

        assert!((telemetry.airspeed_mps - 8.0).abs() < 1.0e-12);
        assert!((telemetry.groundspeed_mps - 10.0).abs() < 1.0e-12);
        assert_eq!(
            telemetry.wind_velocity_ned_mps.components(),
            [2.0, 0.0, 0.0]
        );
    }
}
