use std::alloc::{alloc, dealloc, Layout};
use std::sync::Mutex;

use collision_checking::test_utils::{
    malloc_counter_disable, malloc_counter_get_allocations, malloc_counter_get_frees,
    malloc_counter_init_and_clear, malloc_counter_is_available, CountingAllocator,
};

#[global_allocator]
static GLOBAL_ALLOCATOR: CountingAllocator = CountingAllocator;

static TEST_LOCK: Mutex<()> = Mutex::new(());

#[test]
fn malloc_counter_sees_box_new_and_drop() {
    let _guard = TEST_LOCK.lock().expect("test lock must not be poisoned");
    if !malloc_counter_is_available() {
        return;
    }

    malloc_counter_init_and_clear();
    assert_eq!(malloc_counter_get_allocations(), 0);
    assert_eq!(malloc_counter_get_frees(), 0);

    let value = Box::new([0_u8; 10]);
    std::hint::black_box(&value);
    assert_eq!(malloc_counter_get_allocations(), 1);
    assert_eq!(malloc_counter_get_frees(), 0);

    drop(value);

    assert_eq!(malloc_counter_get_allocations(), 1);
    assert_eq!(malloc_counter_get_frees(), 1);
    malloc_counter_disable();
}

#[test]
fn malloc_counter_sees_raw_alloc_and_dealloc() {
    let _guard = TEST_LOCK.lock().expect("test lock must not be poisoned");
    if !malloc_counter_is_available() {
        return;
    }

    malloc_counter_init_and_clear();
    assert_eq!(malloc_counter_get_allocations(), 0);
    assert_eq!(malloc_counter_get_frees(), 0);

    let layout = Layout::array::<u8>(10).expect("layout must be valid");
    let ptr = unsafe { alloc(layout) };
    std::hint::black_box(ptr);
    assert_eq!(malloc_counter_get_allocations(), 1);
    assert_eq!(malloc_counter_get_frees(), 0);

    unsafe {
        dealloc(ptr, layout);
    }

    assert_eq!(malloc_counter_get_allocations(), 1);
    assert_eq!(malloc_counter_get_frees(), 1);
    malloc_counter_disable();
}
