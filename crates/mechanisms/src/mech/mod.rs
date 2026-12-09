//! Mechanism check, as a CAD constraint check: which joints can move at the workbench pose, and
//! which are locked because other joints on the same sub-grids fight them (two pivots whose axes
//! do not line up, a loop of joints that cannot close as it moves).


mod hulls;
mod mobility;
mod pick;
mod report;
mod settle;
mod sweep;
#[cfg(test)]
mod tests;

pub use hulls::{hulls, Hull};
pub use mobility::{fixed_bodies, mechanisms, mobility, mobility_near, on_loops, Mobility};
pub use pick::pick;
pub use report::{Report, Status};
pub use settle::Settler;
pub use sweep::{loop_rubs, sweep, Contact, Reach, Rub, Sweep};
