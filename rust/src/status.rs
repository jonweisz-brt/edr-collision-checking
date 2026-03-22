use core::fmt;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum StatusCode {
    #[default]
    Ok,
    Cancelled,
    Unknown,
    InvalidArgument,
    DeadlineExceeded,
    NotFound,
    AlreadyExists,
    PermissionDenied,
    ResourceExhausted,
    FailedPrecondition,
    Aborted,
    OutOfRange,
    Unimplemented,
    Internal,
    Unavailable,
    DataLoss,
    Unauthenticated,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ErrorMessage {
    #[default]
    None,
    ResultIsNullptr,
    ResultSizeWrong,
    ResultOptionsWrong,
    InputJointVectorSizeWrong,
    ScratchSizeWrong,
    UnknownObject,
    InvalidObjectIdSet,
    InvalidObjectName,
    InvalidObjectId,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[must_use = "status should be checked"]
pub struct Status {
    code: StatusCode,
    message_enum: ErrorMessage,
}

impl Status {
    pub const fn new(code: StatusCode, message_enum: ErrorMessage) -> Self {
        Self { code, message_enum }
    }

    pub const fn code(self) -> StatusCode {
        self.code
    }

    pub const fn message_enum(self) -> ErrorMessage {
        self.message_enum
    }

    pub const fn ok(self) -> bool {
        matches!(self.code, StatusCode::Ok)
    }

    pub const fn is_ok(self) -> bool {
        self.ok()
    }

    pub const fn message_text(self) -> &'static str {
        match self.message_enum {
            ErrorMessage::None => "",
            ErrorMessage::ResultIsNullptr => "result == nullptr.",
            ErrorMessage::ResultSizeWrong => {
                "Result object size doesn't match moving objects size."
            }
            ErrorMessage::ResultOptionsWrong => "Result object doesn't match query options.",
            ErrorMessage::InputJointVectorSizeWrong => "Input joint vector size wrong.",
            ErrorMessage::ScratchSizeWrong => "Scratch size wrong.",
            ErrorMessage::UnknownObject => "Unknown ObjectId.",
            ErrorMessage::InvalidObjectIdSet => "Invalid ObjectIdSet.",
            ErrorMessage::InvalidObjectName => "Invalid object name.",
            ErrorMessage::InvalidObjectId => "Invalid ObjectId (must be in range 0-63).",
        }
    }
}

impl fmt::Display for Status {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.message_text())
    }
}

impl std::error::Error for Status {}

pub const fn ok_status() -> Status {
    Status::new(StatusCode::Ok, ErrorMessage::None)
}
