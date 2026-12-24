use serde_json::json;

use super::CamVerifyParams;
use crate::schema::input_schema_for;
use crate::schema::tests::{assert_keys, assert_strict_keeps_todays_errors};

#[test]
fn schemas_and_the_key_check_agree() {
    assert_keys(input_schema_for::<CamVerifyParams>(), &["cell", "min_area", "setup", "show", "tolerance"]);
}

#[test]
fn strict_keeps_todays_errors() {
    assert_strict_keeps_todays_errors(&[
        ("cam.verify", json!({})),
        ("cam.verify", json!({"setup": 9})),
        ("cam.verify", json!({"tolerance": 0})),
        ("cam.verify", json!({"cell": 50})),
        ("cam.verify", json!({"min_area": -1})),
    ]);
}
