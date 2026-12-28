#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use serde_json::json;
use solidcraft_engine::Sel;

use crate::dialogs::{Dialog, Kind};
use crate::scenario::Harness;
use crate::selection::SelInput;

fn picker(items: Vec<Sel>) -> Dialog {
    let mut input = SelInput::new("Faces", crate::selection::FACES | crate::selection::BODIES, true);
    input.items = items;
    Dialog::new(Kind::PluginPick { dialog: 1 }, vec![input])
}

#[test]
fn picked_faces_are_lit_and_outlined_until_the_form_drops_them() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 10})).unwrap();
    h.settle();
    let name = h.app.session.world_state().unwrap().bodies[0].name.clone();
    let face = |index| Sel::Face { body: name.clone(), index, point: Default::default() };
    let body = Sel::Body { name: name.clone() };
    let (selection, revision) = (h.app.session.selection.clone(), h.app.session.revision);
    let world = crate::open_meshing::shown_world(&h.app);

    h.app.dialog = Some(picker(vec![body.clone(), face(0), face(1)]));
    // The body is not lit whole over its picked faces; each face has its own outline.
    assert_eq!(h.app.highlighted(), vec![face(0), face(1)]);
    assert_eq!(super::outline(&h.app, &world.bodies, &face(0)).len(), 4);
    assert_eq!(super::outline(&h.app, &world.bodies, &body).len(), 12);

    h.app.dialog = Some(picker(vec![body.clone()]));
    assert_eq!(h.app.highlighted(), vec![body]);

    h.app.dialog = None;
    assert!(h.app.highlighted().is_empty());
    assert_eq!((&h.app.session.selection, h.app.session.revision), (&selection, revision));
}
