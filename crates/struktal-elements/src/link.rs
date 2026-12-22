//! Two-joint link component laws (decision 0050).
//!
//! Each component maps the relative displacement `delta = u_J - u_I` of one
//! global DOF to the scalar internal force at J (the corresponding internal
//! force at I is `-F`). Elastic, gap and hook laws are path independent;
//! bilinear is kinematic hardening and carries the plastic slip in the
//! committed link state.

use struktal_core::LinkLaw;

/// Committed state of one link component: plastic slip of the bilinear law.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LinkState {
    pub plastic_slip: f64,
}

/// Trial response of one link component.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkResponse {
    pub force: f64,
    pub tangent: f64,
    pub state: LinkState,
}

/// Initial tangent at zero relative displacement.
pub fn initial_tangent(law: LinkLaw) -> f64 {
    match law {
        LinkLaw::Elastic { stiffness } | LinkLaw::Bilinear { stiffness, .. } => stiffness,
        LinkLaw::Gap { .. } | LinkLaw::Hook { .. } => 0.0,
    }
}

/// Trial force, consistent tangent and trial committed state for `delta`.
pub fn response(law: LinkLaw, delta: f64, committed: LinkState) -> LinkResponse {
    match law {
        LinkLaw::Elastic { stiffness } => {
            LinkResponse { force: stiffness * delta, tangent: stiffness, state: committed }
        }
        LinkLaw::Gap { stiffness, gap } => {
            if delta <= -gap {
                LinkResponse { force: stiffness * (delta + gap), tangent: stiffness, state: committed }
            } else {
                LinkResponse { force: 0.0, tangent: 0.0, state: committed }
            }
        }
        LinkLaw::Hook { stiffness, gap } => {
            if delta >= gap {
                LinkResponse { force: stiffness * (delta - gap), tangent: stiffness, state: committed }
            } else {
                LinkResponse { force: 0.0, tangent: 0.0, state: committed }
            }
        }
        LinkLaw::Bilinear { stiffness, yield_force, hardening } => {
            let slip = committed.plastic_slip;
            let trial = stiffness * (delta - slip);
            // Kinematic hardening h = b k / (1 - b), as in the fiber law.
            let h = hardening * stiffness / (1.0 - hardening);
            let eta = trial - h * slip;
            let boundary_tol = 1e-12 * yield_force.abs().max(1.0);
            if yield_force.is_infinite() || eta.abs() < yield_force - boundary_tol {
                return LinkResponse { force: trial, tangent: stiffness, state: committed };
            }
            let sign = if eta >= 0.0 { 1.0 } else { -1.0 };
            let dgamma = ((eta.abs() - yield_force) / (stiffness + h)).max(0.0);
            let new_slip = slip + dgamma * sign;
            let force = stiffness * (delta - new_slip);
            // At the yield boundary the active branch tangent is plastic so
            // Newton continues on it after a committed step.
            let tangent = if stiffness + h > 0.0 { stiffness * h / (stiffness + h) } else { 0.0 };
            LinkResponse { force, tangent, state: LinkState { plastic_slip: new_slip } }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
    }

    #[test]
    fn elastic_link_matches_the_equivalent_spring() {
        let r = response(LinkLaw::Elastic { stiffness: 2e6 }, 0.003, LinkState::default());
        close(r.force, 6000.0, 1e-9);
        close(r.tangent, 2e6, 1e-9);
        assert_eq!(initial_tangent(LinkLaw::Elastic { stiffness: 2e6 }), 2e6);
    }

    #[test]
    fn gap_and_hook_open_close_and_cycle_without_energy_loss() {
        let gap = LinkLaw::Gap { stiffness: 1e7, gap: 0.002 };
        assert_eq!(initial_tangent(gap), 0.0);
        let open = response(gap, 0.001, LinkState::default());
        assert_eq!((open.force, open.tangent), (0.0, 0.0));
        let contact = response(gap, -0.003, LinkState::default());
        close(contact.force, -1e4, 1e-9);
        close(contact.tangent, 1e7, 1e-9);
        // Closing, touching and reopening returns along the same curve.
        let touch = response(gap, -0.002, LinkState::default());
        close(touch.force, 0.0, 1e-12);
        close(touch.tangent, 1e7, 1e-9);
        let reopened = response(gap, 0.001, LinkState::default());
        assert_eq!((reopened.force, reopened.tangent), (0.0, 0.0));

        let hook = LinkLaw::Hook { stiffness: 5e6, gap: 0.001 };
        let slack = response(hook, 0.0005, LinkState::default());
        assert_eq!((slack.force, slack.tangent), (0.0, 0.0));
        let taut = response(hook, 0.002, LinkState::default());
        close(taut.force, 5000.0, 1e-9);
        close(taut.tangent, 5e6, 1e-9);
        let releasing = response(hook, 0.001, LinkState::default());
        close(releasing.force, 0.0, 1e-12);
    }

    #[test]
    fn bilinear_link_yields_hardens_unloads_and_dissipates_in_a_cycle() {
        let (k, fy, b) = (1e6, 1000.0, 0.02);
        let law = LinkLaw::Bilinear { stiffness: k, yield_force: fy, hardening: b };
        let dy = fy / k;
        let elastic = response(law, 0.5 * dy, LinkState::default());
        close(elastic.force, 500.0, 1e-6);
        close(elastic.tangent, k, 1e-6);
        let yielded = response(law, 2.0 * dy, LinkState::default());
        close(yielded.force, fy + b * k * dy, 1e-4);
        close(yielded.tangent, b * k, 1e-3);
        assert!(yielded.state.plastic_slip > 0.0);
        // Unloading is elastic.
        let unloaded = response(law, dy, yielded.state);
        close(unloaded.force, yielded.force - k * dy, 1e-3);
        close(unloaded.tangent, k, 1e-6);
        // Reverse loading yields at the opposite face and dissipates energy:
        // the work around a symmetric loop is positive.
        let reverse = response(law, -2.0 * dy, yielded.state);
        let reverse2 = response(law, -4.0 * dy, reverse.state);
        assert!(reverse2.force < -fy);
        assert!(reverse2.state.plastic_slip < 0.0);
        let back = response(law, 0.0, reverse2.state);
        let loop_work = 0.5 * (500.0 + yielded.force) * (2.0 * dy)
            + 0.5 * (yielded.force + reverse2.force) * (-4.0 * dy)
            + 0.5 * (reverse2.force + back.force) * (4.0 * dy);
        assert!(loop_work > 0.0, "hysteresis loop work {loop_work}");
        // Tangent consistency on the active branch by finite differences
        // from a fresh state inside the plastic branch.
        let h = 1e-9;
        let plus = response(law, 2.0 * dy + h, LinkState::default());
        let minus = response(law, 2.0 * dy - h, LinkState::default());
        close(yielded.tangent, (plus.force - minus.force) / (2.0 * h), 1e-2);
    }
}
