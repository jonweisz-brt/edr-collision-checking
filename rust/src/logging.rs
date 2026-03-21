use core::fmt;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PanicParameters {
    pub file: &'static str,
    pub line: u32,
    pub function: &'static str,
    pub message: Option<&'static str>,
}

#[cold]
#[inline(never)]
pub fn panic(params: PanicParameters) -> ! {
    match params.message {
        Some(message) => std::panic!("PANIC at {}:{}: {}", params.file, params.line, message),
        None => std::panic!("PANIC at {}:{}", params.file, params.line),
    }
}

#[cold]
#[inline(never)]
pub fn panicf(params: PanicParameters, args: fmt::Arguments<'_>) -> ! {
    match params.message {
        Some(message) => std::panic!(
            "PANIC at {}:{}: {}\n{}",
            params.file,
            params.line,
            message,
            args
        ),
        None => std::panic!("PANIC at {}:{}\n{}", params.file, params.line, args),
    }
}

#[macro_export]
macro_rules! cc_check {
    ($condition:expr $(,)?) => {{
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !$condition {
            $crate::logging::panic($crate::logging::PanicParameters {
                file: file!(),
                line: line!(),
                function: module_path!(),
                message: Some(concat!("Check failed: ", stringify!($condition))),
            });
        }
    }};
    ($condition:expr, $($arg:tt)+) => {{
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !$condition {
            $crate::logging::panicf(
                $crate::logging::PanicParameters {
                    file: file!(),
                    line: line!(),
                    function: module_path!(),
                    message: Some(concat!("Check failed: ", stringify!($condition))),
                },
                format_args!($($arg)+),
            );
        }
    }};
}

#[doc(hidden)]
#[macro_export]
macro_rules! __cc_check_compare {
    ($lhs:expr, $op:tt, $rhs:expr $(,)?) => {{
        let lhs_value = &$lhs;
        let rhs_value = &$rhs;
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !(*lhs_value $op *rhs_value) {
            $crate::logging::panic($crate::logging::PanicParameters {
                file: file!(),
                line: line!(),
                function: module_path!(),
                message: Some(concat!(
                    "Check failed: ",
                    stringify!($lhs),
                    " ",
                    stringify!($op),
                    " ",
                    stringify!($rhs)
                )),
            });
        }
    }};
    ($lhs:expr, $op:tt, $rhs:expr, $($arg:tt)+) => {{
        let lhs_value = &$lhs;
        let rhs_value = &$rhs;
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !(*lhs_value $op *rhs_value) {
            $crate::logging::panicf(
                $crate::logging::PanicParameters {
                    file: file!(),
                    line: line!(),
                    function: module_path!(),
                    message: Some(concat!(
                        "Check failed: ",
                        stringify!($lhs),
                        " ",
                        stringify!($op),
                        " ",
                        stringify!($rhs)
                    )),
                },
                format_args!($($arg)+),
            );
        }
    }};
}

#[macro_export]
macro_rules! cc_check_eq {
    ($lhs:expr, $rhs:expr $(,)?) => {
        $crate::__cc_check_compare!($lhs, ==, $rhs)
    };
    ($lhs:expr, $rhs:expr, $($arg:tt)+) => {
        $crate::__cc_check_compare!($lhs, ==, $rhs, $($arg)+)
    };
}

#[macro_export]
macro_rules! cc_check_ne {
    ($lhs:expr, $rhs:expr $(,)?) => {
        $crate::__cc_check_compare!($lhs, !=, $rhs)
    };
    ($lhs:expr, $rhs:expr, $($arg:tt)+) => {
        $crate::__cc_check_compare!($lhs, !=, $rhs, $($arg)+)
    };
}

#[macro_export]
macro_rules! cc_check_le {
    ($lhs:expr, $rhs:expr $(,)?) => {
        $crate::__cc_check_compare!($lhs, <=, $rhs)
    };
    ($lhs:expr, $rhs:expr, $($arg:tt)+) => {
        $crate::__cc_check_compare!($lhs, <=, $rhs, $($arg)+)
    };
}

#[macro_export]
macro_rules! cc_check_lt {
    ($lhs:expr, $rhs:expr $(,)?) => {
        $crate::__cc_check_compare!($lhs, <, $rhs)
    };
    ($lhs:expr, $rhs:expr, $($arg:tt)+) => {
        $crate::__cc_check_compare!($lhs, <, $rhs, $($arg)+)
    };
}

#[macro_export]
macro_rules! cc_check_ge {
    ($lhs:expr, $rhs:expr $(,)?) => {
        $crate::__cc_check_compare!($lhs, >=, $rhs)
    };
    ($lhs:expr, $rhs:expr, $($arg:tt)+) => {
        $crate::__cc_check_compare!($lhs, >=, $rhs, $($arg)+)
    };
}

#[macro_export]
macro_rules! cc_check_gt {
    ($lhs:expr, $rhs:expr $(,)?) => {
        $crate::__cc_check_compare!($lhs, >, $rhs)
    };
    ($lhs:expr, $rhs:expr, $($arg:tt)+) => {
        $crate::__cc_check_compare!($lhs, >, $rhs, $($arg)+)
    };
}

#[macro_export]
macro_rules! cc_panic {
    () => {{
        $crate::logging::panic($crate::logging::PanicParameters {
            file: file!(),
            line: line!(),
            function: module_path!(),
            message: None,
        })
    }};
    ($($arg:tt)+) => {{
        $crate::logging::panicf(
            $crate::logging::PanicParameters {
                file: file!(),
                line: line!(),
                function: module_path!(),
                message: None,
            },
            format_args!($($arg)+),
        )
    }};
}
