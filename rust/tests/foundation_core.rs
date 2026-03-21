use std::collections::HashSet;
use std::fmt::Debug;
use std::hash::Hash;
use std::panic::{self, UnwindSafe};

use collision_checking::{ErrorMessage, Status, StatusCode, TypedIdInt, Vector};
use num_traits::{Bounded, FromPrimitive, PrimInt};

fn panic_message<F>(f: F) -> String
where
    F: FnOnce() + UnwindSafe,
{
    match panic::catch_unwind(f) {
        Ok(()) => String::new(),
        Err(payload) => {
            if let Some(message) = payload.downcast_ref::<String>() {
                message.clone()
            } else if let Some(message) = payload.downcast_ref::<&str>() {
                (*message).to_owned()
            } else {
                "<non-string panic>".to_owned()
            }
        }
    }
}

fn assert_typed_id_ops<T>()
where
    T: PrimInt + Bounded + FromPrimitive + Hash + Debug,
{
    let one = TypedIdInt::new(T::one());
    let two = TypedIdInt::new(T::from_u8(2).unwrap());

    assert_eq!(one + two, T::from_u8(3).unwrap());
    assert_eq!(two - one, T::one());

    assert_eq!(one, T::one());
    let one_copy = one;
    assert_eq!(one, one_copy);
    assert_ne!(one, two);
    assert_ne!(one, T::from_u8(2).unwrap());
    assert_eq!(TypedIdInt::<T>::min(), T::min_value());
    assert_eq!(TypedIdInt::<T>::max(), T::max_value());

    let mut set = HashSet::new();
    set.insert(TypedIdInt::new(T::zero()));
    set.insert(TypedIdInt::new(T::one()));

    assert!(set.contains(&TypedIdInt::new(T::zero())));
    assert!(set.contains(&TypedIdInt::new(T::one())));
}

#[test]
fn typed_id_int_operators_and_hashing_work() {
    assert_typed_id_ops::<u8>();
    assert_typed_id_ops::<u16>();
    assert_typed_id_ops::<u32>();
    assert_typed_id_ops::<u64>();
    assert_typed_id_ops::<i32>();
    assert_typed_id_ops::<i8>();
}

#[test]
fn vector_basic_functionality_works() {
    let mut vec = Vector::<i32>::new();

    assert_eq!(vec.size(), 0);
    assert!(vec.empty());
    assert!(vec.data().is_null());

    vec.resize(0);
    assert_eq!(vec.size(), 0);

    vec.resize(3);
    assert_eq!(vec.size(), 3);
    vec.resize(3);
    assert_eq!(vec.size(), 3);
    assert!(!vec.empty());

    vec[0] = 1;
    vec[1] = 3;
    vec[2] = 2;

    assert_eq!(vec[0], 1);
    assert_eq!(vec[1], 3);
    assert_eq!(vec[2], 2);

    let mut sum = 0;
    for value in &vec {
        sum += value;
    }
    assert_eq!(sum, 6);

    assert_eq!(vec.data(), &vec[0] as *const _);

    let copy = vec.clone();
    assert_eq!(vec[0], copy[0]);
    assert_eq!(vec[1], copy[1]);
    assert_eq!(vec[2], copy[2]);
}

#[test]
fn vector_shrinking_maintains_data() {
    let mut vec = Vector::<i32>::with_size(10);
    for index in 0..vec.size() {
        vec[index] = index as i32;
    }

    vec.resize(5);
    assert_eq!(vec.size(), 5);
    for index in 0..vec.size() {
        assert_eq!(vec[index], index as i32);
    }
}

#[test]
fn vector_growing_maintains_data() {
    let mut vec = Vector::<i32>::with_size(10);
    for index in 0..vec.size() {
        vec[index] = index as i32;
    }

    vec.resize(15);
    assert_eq!(vec.size(), 15);
    for index in 0..10 {
        assert_eq!(vec[index], index as i32);
    }
}

#[test]
fn status_tracks_code_and_message() {
    let ok = Status::default();
    assert!(ok.ok());
    assert_eq!(ok.code(), StatusCode::Ok);
    assert_eq!(ok.message_enum(), ErrorMessage::None);
    assert_eq!(ok.message_text(), "");

    let status = Status::new(StatusCode::InvalidArgument, ErrorMessage::ResultSizeWrong);
    assert!(!status.ok());
    assert_eq!(status.code(), StatusCode::InvalidArgument);
    assert_eq!(status.message_enum(), ErrorMessage::ResultSizeWrong);
    assert_eq!(
        status.message_text(),
        "Result object size doesn't match moving objects size.",
    );
    assert_eq!(
        status.to_string(),
        "Result object size doesn't match moving objects size."
    );
}

#[test]
fn check_macros_panic_with_expected_messages() {
    assert!(panic::catch_unwind(|| collision_checking::cc_check!(true)).is_ok());

    let message = panic_message(|| collision_checking::cc_check!(false));
    assert!(message.contains("Check failed: false"));

    let message = panic_message(|| collision_checking::cc_check_lt!(2, 1, "extra context"));
    assert!(message.contains("Check failed: 2 < 1"));
    assert!(message.contains("extra context"));

    let message = panic_message(|| collision_checking::cc_panic!("custom {}", 7));
    assert!(message.contains("custom 7"));
}
