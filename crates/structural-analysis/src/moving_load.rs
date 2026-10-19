//! Moving loads and influence lines for a 3-D frame.
//!
//! A [`Lane`] is a straight traffic path built from a chain of connected,
//! collinear members of a [`FrameModel3D`].  A [`Vehicle`] is a set of axle
//! loads with longitudinal offsets.  [`MovingLoad`] sweeps the vehicle along
//! the lane and, at each position, applies the on-lane axle loads and solves
//! the model, recording a scalar response to build an **envelope** or
//! **influence line**.
//!
//! # Conventions
//!
//! - The lane is traversed in the direction `node_i → node_j` of its first
//!   member; every subsequent member must continue from the previous member's
//!   `node_j`.
//! - Axle `offset` is the distance behind the vehicle reference point
//!   (`offset = 0` is the reference; larger offsets trail it) and must be
//!   non-negative.
//! - `direction` is the **global** unit vector of the applied load (e.g.
//!   `[0.0, 0.0, -1.0]` for downward gravity).  `magnitude` may be negative,
//!   reversing that direction.
//! - At lane position `s` (arc length from the lane start), axle `k` sits at
//!   `s + offset_k`; axles outside `[0, lane_length]` are ignored.
//!
//! # Cost
//!
//! [`MovingLoad::envelope`] solves the model once per vehicle position.  This
//! is the direct (influence-free) approach; keep `step` coarse for large
//! models.
//!
//! # Example
//!
//! ```
//! # use structural_analysis::{FrameModel3D, FrameSection3D, Lane, Axle, Vehicle, MovingLoad, Dof3D};
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut model = FrameModel3D::new();
//! let a = model.add_node(0.0, 0.0, 0.0)?;
//! let b = model.add_node(4.0, 0.0, 0.0)?;
//! let m = model.add_member(a, b, FrameSection3D::new(200e9, 80e9, 1e-2, 1e-4, 2e-4, 3e-4)?,
//!                          [0.0, 0.0, 1.0])?;
//! model.fix_node(a)?; // cantilever
//!
//! let lane = Lane::from_members(&model, &[m])?;
//! let vehicle = Vehicle::new(vec![Axle::new(0.0, 1.0)?])?; // unit load
//! let moving = MovingLoad::new(lane, vehicle, [0.0, 0.0, -1.0])?;
//!
//! // Base reaction moment about global Y grows linearly with the load position.
//! let env = moving.envelope(&model, 1.0, |r| r.reaction(a, Dof3D::Ry).unwrap().abs())?;
//! assert_eq!(env.samples().len(), 5);
//! # Ok(())
//! # }
//! ```

use crate::beam_fem::FemError;
use crate::frame3d::{FrameAnalysisResult3D, FrameModel3D};

/// A single axle: a load of given `magnitude` at a longitudinal `offset`
/// behind the vehicle reference point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axle {
    offset: f64,
    magnitude: f64,
}

impl Axle {
    /// Create an axle.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `offset` is non-finite or negative, or if
    /// `magnitude` is non-finite.
    pub fn new(offset: f64, magnitude: f64) -> Result<Self, FemError> {
        if !offset.is_finite() || offset < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "axle offset must be finite and non-negative, got {offset}"
            )));
        }
        if !magnitude.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "axle magnitude must be finite, got {magnitude}"
            )));
        }
        Ok(Self { offset, magnitude })
    }

    /// Longitudinal offset behind the reference point.
    pub fn offset(&self) -> f64 {
        self.offset
    }

    /// Load magnitude.
    pub fn magnitude(&self) -> f64 {
        self.magnitude
    }
}

/// A vehicle: an ordered set of axle loads.
#[derive(Debug, Clone, PartialEq)]
pub struct Vehicle {
    axles: Vec<Axle>,
}

impl Vehicle {
    /// Create a vehicle from its axles.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `axles` is empty.
    pub fn new(axles: Vec<Axle>) -> Result<Self, FemError> {
        if axles.is_empty() {
            return Err(FemError::InvalidInput(
                "vehicle must have at least one axle".to_string(),
            ));
        }
        Ok(Self { axles })
    }

    /// The axles.
    pub fn axles(&self) -> &[Axle] {
        &self.axles
    }

    /// Largest axle offset (the trailing-axle offset).
    pub fn max_offset(&self) -> f64 {
        self.axles.iter().map(|a| a.offset).fold(0.0, f64::max)
    }

    /// Sum of axle magnitudes (the total vehicle load).
    pub fn total_load(&self) -> f64 {
        self.axles.iter().map(|a| a.magnitude).sum()
    }
}

/// A straight traffic lane: an ordered chain of connected, collinear members.
#[derive(Debug, Clone)]
pub struct Lane {
    members: Vec<usize>,
    segment_start: Vec<f64>,
    segment_len: Vec<f64>,
    length: f64,
}

impl Lane {
    /// Build a lane from an ordered list of member indices.
    ///
    /// Consecutive members must share an end node (`node_j` of one is
    /// `node_i` of the next) and all member axes must be collinear, so the lane
    /// is a straight line.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `members` is empty, if any index is out of
    /// bounds, if consecutive members are not connected head-to-tail, if the
    /// members are not collinear, or if any member has zero length.
    pub fn from_members(model: &FrameModel3D, members: &[usize]) -> Result<Self, FemError> {
        if members.is_empty() {
            return Err(FemError::InvalidInput(
                "lane requires at least one member".to_string(),
            ));
        }

        let mut segment_start = Vec::with_capacity(members.len());
        let mut segment_len = Vec::with_capacity(members.len());
        let mut cum = 0.0;
        let mut prev_end: Option<usize> = None;
        let mut direction: Option<[f64; 3]> = None;

        for (i, &mi) in members.iter().enumerate() {
            let el = model.member(mi).ok_or_else(|| {
                FemError::InvalidMember(format!(
                    "lane member {mi} out of bounds (max {})",
                    model.n_members().saturating_sub(1)
                ))
            })?;
            let ni = el.node_i();
            let nj = el.node_j();
            if let Some(pe) = prev_end {
                if pe != ni {
                    return Err(FemError::InvalidInput(format!(
                        "lane member {i} (index {mi}) starts at node {ni}, but the \
                         previous member ends at node {pe}; the lane must be connected \
                         head-to-tail"
                    )));
                }
            }

            let pi = node_coords(model, ni)?;
            let pj = node_coords(model, nj)?;
            let len = el.length(pi, pj);
            if len <= 0.0 {
                return Err(FemError::ZeroLengthMember(format!(
                    "lane member {mi} has zero length"
                )));
            }
            let (x_hat, _, _) = el.local_axes(pi, pj)?;
            if let Some(d) = direction {
                let dot = d[0] * x_hat[0] + d[1] * x_hat[1] + d[2] * x_hat[2];
                if dot < 1.0 - 1e-9 {
                    return Err(FemError::InvalidInput(format!(
                        "lane member {mi} is not collinear with the preceding members \
                         (direction dot = {dot})"
                    )));
                }
            } else {
                direction = Some(x_hat);
            }

            segment_start.push(cum);
            segment_len.push(len);
            cum += len;
            prev_end = Some(nj);
        }

        Ok(Self {
            members: members.to_vec(),
            segment_start,
            segment_len,
            length: cum,
        })
    }

    /// The member indices that make up the lane.
    pub fn members(&self) -> &[usize] {
        &self.members
    }

    /// Total lane length.
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Map an arc-length position to a `(member_idx, xi)` pair, where `xi ∈
    /// [0, 1]` is the nondimensional position along that member.
    ///
    /// Returns `None` if `t` lies outside `[0, length]`.
    pub fn segment_at(&self, t: f64) -> Option<(usize, f64)> {
        if !t.is_finite() || t < 0.0 || t > self.length + 1e-9 {
            return None;
        }
        let t = t.clamp(0.0, self.length);
        for k in 0..self.members.len() {
            let start = self.segment_start[k];
            let len = self.segment_len[k];
            if t <= start + len + 1e-12 {
                let xi = if len > 0.0 {
                    ((t - start) / len).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                return Some((self.members[k], xi));
            }
        }
        let last = self.members.len() - 1;
        Some((self.members[last], 1.0))
    }
}

/// A moving load: a [`Vehicle`] traversing a [`Lane`] under a global load
/// direction.
#[derive(Debug, Clone)]
pub struct MovingLoad {
    lane: Lane,
    vehicle: Vehicle,
    direction: [f64; 3],
}

impl MovingLoad {
    /// Create a moving load.
    ///
    /// `direction` is the global load direction; it is normalised internally.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `direction` is non-finite or (nearly)
    /// zero.
    pub fn new(lane: Lane, vehicle: Vehicle, direction: [f64; 3]) -> Result<Self, FemError> {
        if direction.iter().any(|c| !c.is_finite()) {
            return Err(FemError::InvalidInput(format!(
                "load direction must be finite, got {direction:?}"
            )));
        }
        let norm = (direction[0] * direction[0]
            + direction[1] * direction[1]
            + direction[2] * direction[2])
            .sqrt();
        if norm < 1e-12 {
            return Err(FemError::InvalidInput(
                "load direction must be non-zero".to_string(),
            ));
        }
        let direction = [
            direction[0] / norm,
            direction[1] / norm,
            direction[2] / norm,
        ];
        Ok(Self {
            lane,
            vehicle,
            direction,
        })
    }

    /// The lane.
    pub fn lane(&self) -> &Lane {
        &self.lane
    }

    /// The vehicle.
    pub fn vehicle(&self) -> &Vehicle {
        &self.vehicle
    }

    /// The normalised global load direction.
    pub fn direction(&self) -> [f64; 3] {
        self.direction
    }

    /// Vehicle reference positions from `0` to `lane_length`, inclusive.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `step` is non-finite or non-positive.
    pub fn positions(&self, step: f64) -> Result<Vec<f64>, FemError> {
        if !step.is_finite() || step <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "step must be finite and positive, got {step}"
            )));
        }
        let l = self.lane.length;
        let n = (l / step).ceil() as usize;
        let mut v = Vec::with_capacity(n + 1);
        for i in 0..=n {
            v.push((i as f64 * step).min(l));
        }
        if let Some(last) = v.last_mut() {
            *last = l;
        }
        Ok(v)
    }

    /// Apply the vehicle's on-lane axles to `model` at reference position `s`.
    ///
    /// Axles at positions outside `[0, lane_length]` are ignored.  Loads are
    /// transformed into each member's local axes before being added.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if a lane member or its nodes are missing;
    /// [`FemError::InvalidInput`] on invalid local-axis geometry.
    pub fn apply_at(&self, model: &mut FrameModel3D, s: f64) -> Result<(), FemError> {
        if !s.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "vehicle position must be finite, got {s}"
            )));
        }
        for axle in &self.vehicle.axles {
            let t = s + axle.offset;
            let (mi, xi) = match self.lane.segment_at(t) {
                Some(v) => v,
                None => continue,
            };
            let g = [
                self.direction[0] * axle.magnitude,
                self.direction[1] * axle.magnitude,
                self.direction[2] * axle.magnitude,
            ];
            let (fx, fy, fz) = {
                let el = model.member(mi).ok_or_else(|| {
                    FemError::InvalidMember(format!("lane member {mi} out of bounds"))
                })?;
                let pi = node_coords(model, el.node_i())?;
                let pj = node_coords(model, el.node_j())?;
                let (xh, yh, zh) = el.local_axes(pi, pj)?;
                (dot(xh, g), dot(yh, g), dot(zh, g))
            };
            model.add_point_load(mi, xi, fx, fy, fz)?;
        }
        Ok(())
    }

    /// Sweep the vehicle and record `response` at every position.
    ///
    /// The model is cloned for each solve; `model` must already carry its
    /// supports and stiffness.  Any load already on `model` is present in every
    /// sample.
    ///
    /// # Errors
    ///
    /// Propagates [`FemError`] from position generation, load application, and
    /// solving.
    pub fn envelope<F>(
        &self,
        model: &FrameModel3D,
        step: f64,
        response: F,
    ) -> Result<MovingLoadEnvelope, FemError>
    where
        F: Fn(&FrameAnalysisResult3D) -> f64,
    {
        let mut samples = Vec::new();
        for s in self.positions(step)? {
            let mut m = model.clone();
            self.apply_at(&mut m, s)?;
            let result = m.solve()?;
            samples.push(InfluenceSample {
                position: s,
                value: response(&result),
            });
        }
        Ok(MovingLoadEnvelope { samples })
    }
}

/// A sampled response value at one vehicle position.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InfluenceSample {
    /// Vehicle reference position (arc length along the lane).
    pub position: f64,
    /// The recorded scalar response.
    pub value: f64,
}

/// The result of sweeping a [`MovingLoad`]: sampled values plus extremes.
#[derive(Debug, Clone)]
pub struct MovingLoadEnvelope {
    samples: Vec<InfluenceSample>,
}

impl MovingLoadEnvelope {
    /// All samples, in vehicle-position order.
    pub fn samples(&self) -> &[InfluenceSample] {
        &self.samples
    }

    /// Number of samples.
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    /// `true` if there are no samples.
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// The sample with the smallest value (first minimum on ties).
    pub fn min(&self) -> Option<InfluenceSample> {
        self.samples
            .iter()
            .copied()
            .reduce(|a, b| if b.value < a.value { b } else { a })
    }

    /// The sample with the largest value (first maximum on ties).
    pub fn max(&self) -> Option<InfluenceSample> {
        self.samples
            .iter()
            .copied()
            .reduce(|a, b| if b.value > a.value { b } else { a })
    }
}

/// Compute the influence line of `response` for a unit load moving along
/// `lane` in global `direction`.
///
/// Equivalent to a [`MovingLoad`] with a single unit axle.
///
/// # Errors
///
/// Propagates [`FemError`] from validation and solving.
pub fn influence_line<F>(
    model: &FrameModel3D,
    lane: Lane,
    direction: [f64; 3],
    step: f64,
    response: F,
) -> Result<Vec<InfluenceSample>, FemError>
where
    F: Fn(&FrameAnalysisResult3D) -> f64,
{
    let vehicle = Vehicle::new(vec![Axle::new(0.0, 1.0)?])?;
    let moving = MovingLoad::new(lane, vehicle, direction)?;
    Ok(moving.envelope(model, step, response)?.samples)
}

fn node_coords(model: &FrameModel3D, idx: usize) -> Result<(f64, f64, f64), FemError> {
    model
        .node(idx)
        .map(|n| n.coords())
        .ok_or_else(|| FemError::InvalidNode(format!("node {idx} out of bounds")))
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
