#![no_std]
#![cfg_attr(verus_only, feature(proc_macro_hygiene, cfg_eval))]
//! Platform-independent physics engine and aircraft/environment model.
//!
//! The physics core owns no clock, I/O, random generator, or platform
//! interface. It evaluates explicit state, model, load, and input values.

extern crate alloc;

#[cfg(verus_only)]
use vstd::prelude::*;

mod aerodynamics;
mod aerodynamics_contract;
mod contact;
mod dynamics;
mod flight_control;
mod launch;
mod math;
mod steady_glide;
mod tail_control;
mod tail_simulation;
mod telemetry;
mod wind_field;

pub use aerodynamics::{
    AerodynamicLoadProvider, DragBreakdown, ElementOrientation, ElementReference, ElementalFlow,
    FlowAngles, GroundEffect, HybridAerodynamicLoad, HybridAnchor, HybridEvaluation, HybridModel,
    HybridProxy, HybridSection, HybridSurface, HybridSurfaceGeometry, PlanformSymmetry,
    PolarAnalysisMethod, PolarMomentAxes, PostStallLift, StaticPolar, StaticPolarCoefficients,
    StaticPolarEvaluation, StaticPolarHeightLevel, StaticPolarLoad, StaticPolarMetadata,
    StaticPolarRow, TailAerodynamics, TailIncidence, UniformAir,
};
pub use aerodynamics_contract::{
    AeroError, AerodynamicEvaluationError, AerodynamicStage, HybridError, HybridFlowKind,
    HybridLimit, HybridSite, HybridSurfaceRole,
};
pub use contact::{
    ContactError, TailContactShapeProvider, WaterContactGeometry, WingBendingFactor,
};
pub use flight_control::{ActuatorConfig, ActuatorError, ControlMode, FbwAuthority};
pub use launch::{CompositeCgLaunchConditions, flight_state_from_composite_cg_launch};
pub use steady_glide::{SteadyGlideConditions, SteadyGlideError, SteadyGlideTrim};
pub use tail_control::{
    ControllerReference, PidConfig, PidMemory, PitchController, TailActuatorLimits,
    TailActuatorUpdate, TailAngleOfAttackGuard, TailControlCommands, TailControlError,
    TailControlObservation, TailControlProfile, TailControlUpdate, TailControllerState,
    TailIncidenceRequest, TailPilotIntent, TailPilotPositionCommand, TailPilotPositionIntent,
    TailPilotPositionMapping, TailRateTarget, YawController, advance_tail_actuators,
    advance_tail_control,
};
pub use tail_simulation::{
    TailAppliedControls, TailControlReport, TailControllerSensors, TailFlightTickConfig,
    TailFlightTickError, TailFlightTickInput, TailFlightTickOutcome, TailFlightTickReport,
    TailFlightTickState, TailPilotMotionAdmission, TailWaterContactMoment, TailWaterContactSample,
    advance_tail_flight_tick, advance_tail_flight_tick_with_contact,
    advance_tail_flight_tick_with_contact_report, advance_tail_flight_tick_with_shape_provider,
    observe_tail_controller,
};
pub use telemetry::{FlightTelemetry, FlightTelemetryError, flight_euler_angles};
pub use wind_field::{WindError, WindField};

pub use dynamics::{
    AircraftModel, ConstantLoad, DynamicsError, ExternalLoadProvider, FlightEnergy, FlightState,
    Gravity, LoadError, Momentum, PilotAcceleration, PilotPositionTarget, STANDARD_GRAVITY, Wrench,
    advance, flight_energy, pilot_target_acceleration, total_momentum,
};
pub use math::{
    BodyFrame, BodyPoint, BodyVector, Frame, InertiaTensor, MathError, NedFrame, NedPoint,
    NedVector, Point3, UnitQuaternion, Vector3,
};

/// Number of fixed physics ticks per simulated second, independent of rendering.
///
/// ```
/// assert_eq!(birdman_sim_physics::PHYSICS_HZ, 100);
/// ```
#[cfg_attr(verus_only, vstd::prelude::verus_verify)]
pub const PHYSICS_HZ: u32 = 100;

/// Version of the physical equations and integration semantics used by this core.
///
/// Increment when the same validated model and tick-input sequence can produce a
/// different physical trajectory or terminal state.
///
/// Version 12: upstream rate-target bounds no longer stop the inner PID
/// integrals, mixed Euler/body-rate control axes solve the joint
/// kinematics, height-level trim shares the effective-coefficient path,
/// and the surface area centroid uses the exact linear-chord fraction.
/// The opt-in post-stall lift decay added alongside does not by itself
/// change any existing model's trajectory.
pub const PHYSICS_MODEL_VERSION: u32 = 12;

/// Fixed simulation timestep in seconds.
pub const PHYSICS_DT_SECONDS: f64 = 1.0 / PHYSICS_HZ as f64;

#[cfg(test)]
mod test_aircraft;
#[cfg(test)]
use test_aircraft::TestAircraft;

#[cfg(test)]
mod tests;
