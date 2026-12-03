//! Exact integer geometry: points, segments, polygons, unified shapes and transforms.

mod point;
mod polygon;
mod rect;
pub mod segment;
pub mod shape;
mod transform;

pub use point::{Dir8, Point, orient};
pub use polygon::Polygon;
pub use rect::Rect;
pub use segment::Segment;
pub use shape::{Core, Shape};
pub use transform::{Transform, rotate};
