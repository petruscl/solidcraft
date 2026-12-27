#![allow(clippy::unwrap_used)]
#![cfg(any(target_arch = "x86_64", target_arch = "aarch64"))]

use serde_json::json;

use super::{Asked, Design, HELD_BACK, rebase};

use crate::history_off_thread_tests::{agent_harness, ask_ticket, plugin_package_for_worker_test, reply_to};

/// A design with a rebuild pending beside the window, and a run of the fixture's editing entry.
fn run_during_rebuild(name: &str, edit_meanwhile: bool) {
    let (mut h, tx) = agent_harness();
    let root = plugin_package_for_worker_test(name);
    let path = root.join("sample").to_string_lossy().into_owned();
    let inspected = h.app.run("plugin.inspect", json!({ "path": path })).unwrap();
    h.app.run("solid.box", json!({"length": 4, "width": 4, "height": 4})).unwrap();
    let (release, gate) = std::sync::mpsc::channel();
    h.app.apply_gate = Some(std::sync::Arc::new(std::sync::Mutex::new(gate)));
    h.app.session.start_recheck_for_test();
    assert!(h.app.session.rechecking());
    let (reply, _ticket) =
        ask_ticket(&tx, "engine.execute", json!({"command":"plugin.run","params":{"path":path,"approval":inspected["approval"],"entry":"make"}}));
    for _ in 0..2000 {
        h.frames(1);
        if !h.app.session.rechecking() && h.app.control_held.is_empty() {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    assert!(!h.app.session.rechecking(), "the rebuild was taken before the run");
    if edit_meanwhile {
        h.app.run("solid.box", json!({"length": 2, "width": 2, "height": 2})).unwrap();
    }
    release.send(()).unwrap();
    let response = reply_to(&mut h, &reply);
    if edit_meanwhile {
        assert_eq!(response["ok"], false, "{response}");
        assert_eq!(response["error"], h.app.tr_by_id("ui.plugin_context_changed"), "{response}");
    } else {
        assert_eq!(response["ok"], true, "{response}");
    }
    let _ = std::fs::remove_dir_all(root);
}

#[test]
fn a_run_waits_for_the_rebuild_of_an_opened_design() {
    run_during_rebuild("waits-for-rebuild", false);
}

#[test]
fn an_edit_while_the_run_computes_still_discards_it() {
    run_during_rebuild("edited-meanwhile", true);
}

#[test]
fn an_edit_while_the_run_waits_refuses_it() {
    let (mut h, tx) = agent_harness();
    let root = plugin_package_for_worker_test("edited-while-waiting");
    let path = root.join("sample").to_string_lossy().into_owned();
    let inspected = h.app.run("plugin.inspect", json!({ "path": path })).unwrap();
    h.app.run("solid.box", json!({"length": 4, "width": 4, "height": 4})).unwrap();
    HELD_BACK.set(true);
    h.app.session.start_recheck_for_test();
    let (reply, _ticket) =
        ask_ticket(&tx, "engine.execute", json!({"command":"plugin.run","params":{"path":path,"approval":inspected["approval"],"entry":"make"}}));
    h.frames(3);
    assert!(!h.app.control_held.is_empty(), "the run waits");
    h.app.run("solid.box", json!({"length": 2, "width": 2, "height": 2})).unwrap();
    HELD_BACK.set(false);
    let response = reply_to(&mut h, &reply);
    assert_eq!(response["ok"], false, "{response}");
    assert_eq!(response["error"], h.app.tr_by_id("ui.plugin_edited_while_waiting"), "{response}");
    let _ = std::fs::remove_dir_all(root);
}

#[test]
fn a_revision_the_rebuild_changes_is_not_taken_for_an_edit() {
    let at = |revision| Design { session: 1, document: "d".into(), revision };
    let mut asked = [Asked { serial: 1, design: at(4) }, Asked { serial: 2, design: at(5) }];
    // The rebuild takes the design from 5 to 6; the first run was asked before an edit.
    rebase(&mut asked, &at(5), &at(6));
    assert_eq!(asked[0].design, at(4));
    assert_eq!(asked[1].design, at(6));
}
