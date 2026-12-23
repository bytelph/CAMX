#pragma once

// CAM 统一错误码 / 校验结果（方案 §2.1 Core 职责、§6.2 任务执行要求）。

#include <string>
#include <utility>
#include <vector>

namespace camx::cam {

enum class ErrorCode {
    Ok = 0,
    InvalidArgument,
    InvalidGeometry,
    EmptyGeometry,
    GeometryNotFound,
    ReferenceLost,
    ToolInvalid,
    ParameterInvalid,
    RegionInvalid,
    OffsetFailed,
    BooleanFailed,
    IntersectionFailed,
    PathEmpty,
    PathInvalid,
    KinematicsUnreachable,
    AxisLimitExceeded,
    PostInvalid,
    IoError,
    SerializationError,
    NotSupported,
    Cancelled,
    InternalError
};

inline const char* errorCodeName(ErrorCode code) {
    switch (code) {
    case ErrorCode::Ok: return "Ok";
    case ErrorCode::InvalidArgument: return "InvalidArgument";
    case ErrorCode::InvalidGeometry: return "InvalidGeometry";
    case ErrorCode::EmptyGeometry: return "EmptyGeometry";
    case ErrorCode::GeometryNotFound: return "GeometryNotFound";
    case ErrorCode::ReferenceLost: return "ReferenceLost";
    case ErrorCode::ToolInvalid: return "ToolInvalid";
    case ErrorCode::ParameterInvalid: return "ParameterInvalid";
    case ErrorCode::RegionInvalid: return "RegionInvalid";
    case ErrorCode::OffsetFailed: return "OffsetFailed";
    case ErrorCode::BooleanFailed: return "BooleanFailed";
    case ErrorCode::IntersectionFailed: return "IntersectionFailed";
    case ErrorCode::PathEmpty: return "PathEmpty";
    case ErrorCode::PathInvalid: return "PathInvalid";
    case ErrorCode::KinematicsUnreachable: return "KinematicsUnreachable";
    case ErrorCode::AxisLimitExceeded: return "AxisLimitExceeded";
    case ErrorCode::PostInvalid: return "PostInvalid";
    case ErrorCode::IoError: return "IoError";
    case ErrorCode::SerializationError: return "SerializationError";
    case ErrorCode::NotSupported: return "NotSupported";
    case ErrorCode::Cancelled: return "Cancelled";
    case ErrorCode::InternalError: return "InternalError";
    }
    return "Unknown";
}

struct ValidationMessage {
    ErrorCode code = ErrorCode::Ok;
    std::string text;
};

// validate()/generate() 的通用返回。ok() 只表示没有错误级消息。
struct ValidationResult {
    std::vector<ValidationMessage> messages;

    bool ok() const {
        for (const auto& m : messages)
            if (m.code != ErrorCode::Ok)
                return false;
        return true;
    }

    void error(ErrorCode code, std::string text) {
        messages.push_back({code, std::move(text)});
    }

    void warning(std::string text) {
        messages.push_back({ErrorCode::Ok, std::move(text)});
    }

    std::string joined(const char* sep = "; ") const {
        std::string out;
        for (std::size_t i = 0; i < messages.size(); ++i) {
            if (i) out += sep;
            out += errorCodeName(messages[i].code);
            out += ": ";
            out += messages[i].text;
        }
        return out;
    }
};

} // namespace camx::cam
