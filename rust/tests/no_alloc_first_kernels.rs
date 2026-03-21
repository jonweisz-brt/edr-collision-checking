use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use collision_checking::{
    distance_squared_box_box, distance_squared_point_box, distance_squared_point_point,
    distance_squared_point_segment, distance_squared_segment_box, distance_squared_segment_segment,
    Box, Point, Segment, Vector3x,
};

struct CountingAllocator;

static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
static COUNTING_ENABLED: AtomicBool = AtomicBool::new(false);

#[global_allocator]
static GLOBAL_ALLOCATOR: CountingAllocator = CountingAllocator;

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if COUNTING_ENABLED.load(Ordering::SeqCst) {
            ALLOCATIONS.fetch_add(1, Ordering::SeqCst);
        }
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        if COUNTING_ENABLED.load(Ordering::SeqCst) {
            ALLOCATIONS.fetch_add(1, Ordering::SeqCst);
        }
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

fn assert_no_allocations<F, R>(f: F) -> R
where
    F: FnOnce() -> R,
{
    ALLOCATIONS.store(0, Ordering::SeqCst);
    COUNTING_ENABLED.store(true, Ordering::SeqCst);
    let result = f();
    COUNTING_ENABLED.store(false, Ordering::SeqCst);
    assert_eq!(ALLOCATIONS.load(Ordering::SeqCst), 0);
    result
}

#[test]
fn ported_distance_kernels_do_not_allocate() {
    let point_a = Point {
        center: Vector3x::new(1.1_f64, 1.2, 1.3),
    };
    let point_b = Point {
        center: Vector3x::new(5.1_f64, 6.2, -7.3),
    };
    let _ = assert_no_allocations(|| distance_squared_point_point(&point_a, &point_b));

    let segment = Segment {
        center: Vector3x::new(0.1_f64, -0.2, 0.3),
        direction: Vector3x::new(1.0_f64, 0.0, 0.0),
        half_length: 0.7_f64,
    };
    let point = Point {
        center: Vector3x::new(1.5_f64, 0.5, -0.3),
    };
    let _ = assert_no_allocations(|| distance_squared_point_segment(&point, &segment));

    let oriented_box = Box {
        center: Vector3x::new(0.2_f64, -0.4, 0.8),
        box_rotation_world: nalgebra::Matrix3::identity(),
        half_lengths: Vector3x::new(0.5_f64, 0.6, 0.7),
    };
    let _ = assert_no_allocations(|| distance_squared_point_box(&point, &oriented_box));

    let segment_a = Segment {
        center: Vector3x::new(-0.4_f64, 0.2, 0.1),
        direction: Vector3x::new(1.0_f64, 0.0, 0.0),
        half_length: 0.8_f64,
    };
    let segment_b = Segment {
        center: Vector3x::new(0.3_f64, -0.1, 0.6),
        direction: Vector3x::new(0.0_f64, 1.0, 0.0),
        half_length: 0.5_f64,
    };
    let _ = assert_no_allocations(|| distance_squared_segment_segment(&segment_a, &segment_b));

    let segment_box = Box {
        center: Vector3x::new(0.0_f64, 0.1, -0.2),
        box_rotation_world: nalgebra::Matrix3::identity(),
        half_lengths: Vector3x::new(0.4_f64, 0.5, 0.6),
    };
    let _ = assert_no_allocations(|| distance_squared_segment_box(&segment_a, &segment_box));

    let box_a = Box {
        center: Vector3x::new(0.0_f64, 0.0, 0.0),
        box_rotation_world: nalgebra::Matrix3::identity(),
        half_lengths: Vector3x::new(0.5_f64, 0.6, 0.7),
    };
    let box_b = Box {
        center: Vector3x::new(1.2_f64, -0.3, 0.4),
        box_rotation_world: nalgebra::Matrix3::identity(),
        half_lengths: Vector3x::new(0.3_f64, 0.2, 0.4),
    };
    let _ = assert_no_allocations(|| distance_squared_box_box(&box_a, &box_b));
}
