//! Exact integer geometry: points, segments, polygons, unified shapes and transforms.

pub mod edge_index;
mod point;
mod polygon;
mod rect;
pub mod segment;
pub mod shape;
mod transform;

pub use edge_index::EdgeIndex;
pub use point::{Dir8, Point, orient};
pub use polygon::Polygon;
pub use rect::Rect;
pub use segment::Segment;
pub use shape::{Core, Shape};
pub use transform::{Transform, rotate};
