//! One error type for every API handler.
//!
//! The body is always `{"ok": false, "error": "..."}`: the SPA renders
//! `error` verbatim in a toast, so the message has to be written for a person,
//! not for a log parser.

use axum::Json;
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use serde_json::json;

/// An API failure with the status code the client should see.
#[derive(Debug, Clone)]
pub struct ApiError {
    status: StatusCode,
    message: String,
}

impl ApiError {
    pub fn new(status: StatusCode, message: impl Into<String>) -> Self {
        Self {
            status,
            message: message.into(),
        }
    }

    pub fn bad_request(message: impl Into<String>) -> Self {
        Self::new(StatusCode::BAD_REQUEST, message)
    }

    pub fn unauthorized() -> Self {
        Self::new(
            StatusCode::UNAUTHORIZED,
            "missing or invalid token; append `?token=<token>` or send \
             `Authorization: Bearer <token>`",
        )
    }

    pub fn not_found(message: impl Into<String>) -> Self {
        Self::new(StatusCode::NOT_FOUND, message)
    }

    pub fn internal(message: impl Into<String>) -> Self {
        Self::new(StatusCode::INTERNAL_SERVER_ERROR, message)
    }
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        (
            self.status,
            Json(json!({ "ok": false, "error": self.message })),
        )
            .into_response()
    }
}

impl From<robospace_core::Error> for ApiError {
    fn from(error: robospace_core::Error) -> Self {
        Self::internal(error.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use http_body_util::BodyExt;

    async fn body(response: Response) -> serde_json::Value {
        let bytes = response.into_body().collect().await.unwrap().to_bytes();
        serde_json::from_slice(&bytes).unwrap()
    }

    #[tokio::test]
    async fn every_constructor_maps_to_its_status() {
        let cases = [
            (ApiError::bad_request("bad input"), StatusCode::BAD_REQUEST),
            (ApiError::unauthorized(), StatusCode::UNAUTHORIZED),
            (ApiError::not_found("no such thing"), StatusCode::NOT_FOUND),
            (
                ApiError::internal("boom"),
                StatusCode::INTERNAL_SERVER_ERROR,
            ),
            (
                ApiError::new(StatusCode::IM_A_TEAPOT, "short and stout"),
                StatusCode::IM_A_TEAPOT,
            ),
        ];
        for (error, expected) in cases {
            let response = error.into_response();
            assert_eq!(response.status(), expected);
            let value = body(response).await;
            assert_eq!(value["ok"], false);
            assert!(
                value["error"]
                    .as_str()
                    .is_some_and(|message| !message.is_empty())
            );
        }
    }

    #[tokio::test]
    async fn the_unauthorized_message_names_both_token_forms() {
        let value = body(ApiError::unauthorized().into_response()).await;
        let message = value["error"].as_str().unwrap();
        assert!(message.contains("?token="));
        assert!(message.contains("Authorization: Bearer"));
    }

    #[tokio::test]
    async fn core_errors_are_internal_and_keep_their_prefix() {
        let error: ApiError = robospace_core::Error::Config("bad yaml".into()).into();
        let response = error.into_response();
        assert_eq!(response.status(), StatusCode::INTERNAL_SERVER_ERROR);
        let value = body(response).await;
        assert_eq!(value["error"], "configuration error: bad yaml");
    }
}
