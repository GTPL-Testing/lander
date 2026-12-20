//! Named vehicle configurations. The default (`full_scale`) comes from the `vehicle` crate;
//! `old_monarch` keeps the original hardcoded flight-software values for comparisons only.

mod from_vehicle_crate;
mod monarch;
mod old_monarch;

pub use from_vehicle_crate::{from_vehicle_params, full_scale};
pub use monarch::monarch;
pub use old_monarch::old_monarch;
