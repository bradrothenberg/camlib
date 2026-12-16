use camlib::{
    holes::{DrillingOperation, DrillingPlan, Hand, TappingOperation, TappingPlan},
    motion::{Curve, Event, Motion, MoveKind, ProgramValidator, SpindleDirection},
    pocket::Operation,
    stock::Stock,
    stream::StreamManifest,
    tool::ToolAssembly,
};
use std::sync::atomic::AtomicBool;

fn fixture() -> StreamManifest {
    serde_json::from_str(include_str!("../fixtures/operations/holes.json")).unwrap()
}
/// M5 tap modeled by its 4.2 mm drill diameter, 12 mm thread.
fn tap_tool() -> ToolAssembly {
    let mut tool = fixture().tools[1].clone();
    tool.id = "m5".into();
    tool.cutter.id = "m5-tap".into();
    tool.cutter.diameter_mm = 4.;
    tool.cutter.cutting_length_mm = 12.;
    tool.cutter.shank_diameter_mm = 4.;
    tool.cutter.center_cutting = false;
    tool
}
fn operation() -> TappingOperation {
    TappingOperation {
        peck_mm: None,
        limits: None,
        id: "tap".into(),
        tool: "m5".into(),
        centers_mm: vec![[10., 12.], [28., 12.]],
        pitch_mm: 0.8,
        hand: Hand::Right,
        depth_z_mm: 5.,
        bottom_clearance_mm: None,
        clearance_z_mm: 12.,
        spindle_rpm: 500.,
        tolerance_mm: 1e-5,
        work_offset: 1,
        tool_number: 3,
        length_register: 3,
        coolant: camlib::motion::Coolant::Flood,
        retract_z_mm: Some(11.),
        feed_z_mm: Some(10.5),
    }
}
fn commit(stock: &mut Stock, tool: &ToolAssembly, motion: &Motion) {
    let tool = tool.prepare().unwrap();
    let d = stock
        .preview_sweep(&tool, motion, 1., fixture().sweep, &AtomicBool::new(false))
        .unwrap();
    stock.apply_delta(&d).unwrap();
}
fn drilled(depth: f64) -> Stock {
    let m = fixture();
    let cancel = AtomicBool::new(false);
    let Operation::Drilling(mut drill) = fixture().operations.remove(0) else {
        panic!()
    };
    drill.depth_z_mm = depth;
    let drill: DrillingOperation = drill;
    let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
    let mut plan = DrillingPlan::prepare(
        drill,
        &m.tools[0],
        m.stock.height().unwrap(),
        m.initial_position_mm,
        1,
        &cancel,
    )
    .unwrap();
    while let Some(motion) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
        commit(&mut stock, &m.tools[0], &motion);
    }
    stock
}
fn run(stock: &mut Stock) -> Result<(Vec<Motion>, TappingPlan), String> {
    run_op(stock, operation())
}
fn run_op(stock: &mut Stock, op: TappingOperation) -> Result<(Vec<Motion>, TappingPlan), String> {
    let m = fixture();
    let cancel = AtomicBool::new(false);
    let tool = tap_tool();
    let mut plan = TappingPlan::prepare(
        op,
        &tool,
        m.stock.height().unwrap(),
        m.initial_position_mm,
        1,
        &cancel,
    )?;
    let mut motions = vec![];
    while let Some(motion) = plan.next_motion_with_stock(stock, &cancel)? {
        commit(stock, &tool, &motion);
        motions.push(motion);
    }
    plan.finish_report(&cancel)?;
    Ok((motions, plan))
}

#[test]
fn taps_each_drilled_hole_as_one_synchronized_pair() {
    // The fixture drill is 4 mm; drilled to Z 2 the hole is open below the
    // tap depth 5 less one pitch (bottom clearance) within the proven radius.
    let mut stock = drilled(2.);
    let (motions, plan) = run(&mut stock).unwrap();
    let report = plan.report();
    assert_eq!(report.synchronized_feed_mm_min, 400.);
    assert_eq!(report.r_plane_z_mm, 10.5);
    assert_eq!(report.completed_holes, 2);
    let taps: Vec<_> = motions.iter().filter(|m| m.kind == MoveKind::Tap).collect();
    assert_eq!(taps.len(), 4);
    for pair in taps.chunks(2) {
        let (down, up) = (&pair[0], &pair[1]);
        assert_eq!(down.curve.start()[2], 10.5);
        assert_eq!(down.curve.end()[2], 5.);
        assert_eq!(up.curve.start(), down.curve.end());
        assert_eq!(up.curve.end(), down.curve.start());
        assert_eq!(down.feed_mm_min, Some(400.));
        assert_eq!(up.feed_mm_min, Some(400.));
    }
    // A program with the pair validates; a broken pair does not.
    let m = fixture();
    let program = camlib::motion::Program {
        version: 1,
        id: "p".into(),
        revision: "1".into(),
        units: "mm".into(),
        frame: camlib::motion::WorkFrame::identity(),
        tolerance_mm: 1e-5,
        initial_position_mm: m.initial_position_mm,
        tools: vec![tap_tool()],
        events: vec![],
    };
    let mut events = plan.prefix_events();
    events.extend(motions.iter().map(|m| Event::Motion { motion: m.clone() }));
    let mut validator = ProgramValidator::new(&program, None).unwrap();
    validator.consume(&events).unwrap();
    let down = events
        .iter()
        .position(|e| matches!(e, Event::Motion { motion } if motion.kind == MoveKind::Tap))
        .unwrap();
    let mut broken = events[..=down].to_vec();
    let Event::Motion { motion } = &events[down + 1] else {
        unreachable!()
    };
    let mut wrong = motion.clone();
    wrong.curve = Curve::Line {
        start: motion.curve.start(),
        end: [motion.curve.end()[0], motion.curve.end()[1], 11.],
    };
    broken.push(Event::Motion { motion: wrong });
    let error = ProgramValidator::new(&program, None)
        .unwrap()
        .consume(&broken)
        .err()
        .unwrap();
    assert!(error.contains("tapping return must reverse"), "{error}");
}

#[test]
fn shallow_or_missing_holes_are_refused_before_the_tap_goes_down() {
    let m = fixture();
    let mut fresh = Stock::new(m.stock.height().unwrap().clone()).unwrap();
    let error = run(&mut fresh).err().unwrap();
    assert!(
        error.contains("tapping hole 0: the stock is not proven open"),
        "{error}"
    );
    let mut shallow = drilled(6.);
    let error = run(&mut shallow).err().unwrap();
    assert!(error.contains("drill the hole deeper"), "{error}");
}

fn program() -> camlib::motion::Program {
    let m = fixture();
    camlib::motion::Program {
        version: 1,
        id: "p".into(),
        revision: "1".into(),
        units: "mm".into(),
        frame: camlib::motion::WorkFrame::identity(),
        tolerance_mm: 1e-5,
        initial_position_mm: m.initial_position_mm,
        tools: vec![tap_tool()],
        events: vec![],
    }
}

/// #10: a left-hand tap turns counterclockwise into the hole (M4), with the
/// same synchronized pair; the spindle direction is the thread hand.
#[test]
fn left_hand_tap_runs_the_spindle_counterclockwise() {
    let mut stock = drilled(2.);
    let mut op = operation();
    op.hand = Hand::Left;
    let (motions, plan) = run_op(&mut stock, op).unwrap();
    assert_eq!(plan.report().hand, Hand::Left);
    assert_eq!(plan.report().synchronized_feed_mm_min, 400.);
    let events = plan.prefix_events();
    let spindles: Vec<_> = events
        .iter()
        .filter_map(|e| match e {
            Event::Spindle { rpm, direction } => Some((*rpm, *direction)),
            _ => None,
        })
        .collect();
    assert_eq!(spindles, vec![(500., SpindleDirection::Ccw)]);
    let (right, right_plan) = run(&mut drilled(2.)).unwrap();
    assert!(right_plan.prefix_events().iter().any(|e| matches!(
        e,
        Event::Spindle {
            direction: SpindleDirection::Cw,
            ..
        }
    )));
    // Same motions; only the spindle sense differs.
    assert_eq!(
        right.iter().map(|m| &m.curve).collect::<Vec<_>>(),
        motions.iter().map(|m| &m.curve).collect::<Vec<_>>()
    );
    let mut all = events.clone();
    all.extend(motions.iter().map(|m| Event::Motion { motion: m.clone() }));
    ProgramValidator::new(&program(), None)
        .unwrap()
        .consume(&all)
        .unwrap();
    // Serialized only when left (right is the designation default).
    let json = serde_json::to_value(operation()).unwrap();
    assert!(json.get("hand").is_none());
    let mut left = operation();
    left.hand = Hand::Left;
    assert_eq!(serde_json::to_value(left).unwrap()["hand"], "left");
}

#[test]
fn tapping_with_the_spindle_stopped_is_refused() {
    let mut stock = drilled(2.);
    let (motions, plan) = run(&mut stock).unwrap();
    let mut events: Vec<_> = plan
        .prefix_events()
        .into_iter()
        .map(|e| match e {
            Event::Spindle { direction, .. } => Event::Spindle { rpm: 0., direction },
            e => e,
        })
        .collect();
    events.extend(motions.iter().map(|m| Event::Motion { motion: m.clone() }));
    let error = ProgramValidator::new(&program(), None)
        .unwrap()
        .consume(&events)
        .err()
        .unwrap();
    assert!(error.contains("spindle running"), "{error}");
}

fn pocket_and_drilled_stock(
    stock_top: f64,
    floor_z: f64,
    pockets: &[(f64, f64, f64, f64)],
    centers: &[[f64; 2]],
    drill_depth: f64,
) -> Stock {
    let mut spec = fixture().stock.height().unwrap().clone();
    spec.max_mm[2] = stock_top;
    let mut stock = Stock::new(spec.clone()).unwrap();
    let cancel = AtomicBool::new(false);
    let mut mill = fixture().tools[1].clone();
    mill.cutter.diameter_mm = 8.;
    mill.cutter.cutting_length_mm = stock_top - floor_z + 2.;
    mill.cutter.overall_length_mm = mill.cutter.cutting_length_mm + 20.;
    mill.stickout_mm = mill.cutter.cutting_length_mm + 5.;
    mill.gauge_length_mm = mill.stickout_mm + 20.;
    mill.holders[0].z_min_mm = mill.stickout_mm;
    mill.holders[0].z_max_mm = mill.gauge_length_mm;

    let sweep = fixture().sweep;
    let mill_prep = mill.prepare().unwrap();
    let mut motion_id = 1u64;
    for &(x0, y0, x1, y1) in pockets {
        let mut y = y0;
        while y <= y1 + 1e-6 {
            let cut = Motion {
                id: motion_id,
                operation: "pocket".into(),
                tool: mill.id.clone(),
                curve: Curve::Line {
                    start: [x0, y, floor_z],
                    end: [x1, y, floor_z],
                },
                kind: MoveKind::Cut,
                feed_mm_min: Some(600.),
            };
            motion_id += 1;
            let delta = stock
                .preview_sweep(&mill_prep, &cut, 1., sweep, &cancel)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
            y += 4.;
        }
    }

    let mut drill_tool = fixture().tools[0].clone();
    drill_tool.cutter.cutting_length_mm = stock_top - drill_depth + 5.;
    drill_tool.cutter.overall_length_mm = drill_tool.cutter.cutting_length_mm + 20.;
    drill_tool.stickout_mm = drill_tool.cutter.cutting_length_mm + 5.;
    drill_tool.gauge_length_mm = drill_tool.stickout_mm + 20.;
    drill_tool.holders[0].z_min_mm = drill_tool.stickout_mm;
    drill_tool.holders[0].z_max_mm = drill_tool.gauge_length_mm;
    let Operation::Drilling(mut drill) = fixture().operations.remove(0) else {
        panic!()
    };
    drill.centers_mm = centers.to_vec();
    drill.depth_z_mm = drill_depth;
    drill.clearance_z_mm = stock_top + 2.;
    drill.retract_z_mm = None;
    let mut dplan = DrillingPlan::prepare(
        drill,
        &drill_tool,
        &spec,
        [0., 0., stock_top + 2.],
        motion_id,
        &cancel,
    )
    .unwrap();
    while let Some(m) = dplan.next_motion_with_stock(&stock, &cancel).unwrap() {
        commit(&mut stock, &drill_tool, &m);
    }
    stock
}

#[test]
fn taps_holes_in_a_cleared_pocket_floor_below_thread_length_from_blank_top() {
    use camlib::operation::OperationPlan;

    let mut stock = pocket_and_drilled_stock(
        40.,
        12.,
        &[(6., 8., 32., 16.)],
        &[[10., 12.], [28., 12.]],
        1.5,
    );
    let mut op = operation();
    op.depth_z_mm = 4.;
    op.clearance_z_mm = 42.;
    op.retract_z_mm = Some(14.);
    op.feed_z_mm = Some(13.);

    let cancel = AtomicBool::new(false);
    let tool = tap_tool();
    // Standalone StockSpec-only prepare keeps the conservative blank-top bound.
    let spec_err = TappingPlan::prepare(
        op.clone(),
        &tool,
        stock.spec(),
        [0., 0., 42.],
        1,
        &cancel,
    )
    .err()
    .unwrap();
    assert!(spec_err.contains("exceeds the thread length"), "{spec_err}");

    let Ok(OperationPlan::Tapping(mut plan)) = OperationPlan::prepare_with_stock(
        Operation::Tapping(op),
        &tool,
        &stock,
        [0., 0., 42.],
        100,
        &cancel,
    ) else {
        panic!("expected OperationPlan::Tapping on cleared pocket floor");
    };

    let mut motions = vec![];
    while let Some(m) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
        commit(&mut stock, &tool, &m);
        motions.push(m);
    }
    plan.finish_report(&cancel).unwrap();
    assert_eq!(plan.report().r_plane_z_mm, 13.);
    assert_eq!(plan.report().completed_holes, 2);

    let program = camlib::motion::Program {
        version: 1,
        id: "p".into(),
        revision: "1".into(),
        units: "mm".into(),
        frame: camlib::motion::WorkFrame::identity(),
        tolerance_mm: 1e-5,
        initial_position_mm: [0., 0., 42.],
        tools: vec![tool],
        events: vec![],
    };
    let mut events = plan.prefix_events();
    events.extend(motions.into_iter().map(|motion| Event::Motion { motion }));
    ProgramValidator::new(&program, None)
        .unwrap()
        .consume(&events)
        .unwrap();
}

#[test]
fn pocket_floor_tapping_refuses_uncleared_threads_shank_r_plane_and_inter_pocket_wall() {
    use camlib::reach::{ReachLimit, ReachRefusal};

    let cancel = AtomicBool::new(false);
    // 1. Uncleared blank top with holes drilled deep -> flute thread length refused with ReachRefusal.
    let uncleared = pocket_and_drilled_stock(40., 40., &[], &[[10., 12.], [28., 12.]], 0.5);
    let mut op = operation();
    op.depth_z_mm = 2.;
    op.clearance_z_mm = 42.;
    op.retract_z_mm = None;
    op.feed_z_mm = Some(41.);
    let err = TappingPlan::prepare_with_stock(
        op.clone(),
        &tap_tool(),
        &uncleared,
        [0., 0., 42.],
        1,
        &cancel,
    )
    .err()
    .unwrap();
    let refusal =
        ReachRefusal::parse(&err).unwrap_or_else(|| panic!("expected cutting_length ReachRefusal, got: {err}"));
    assert_eq!(refusal.limit, ReachLimit::CuttingLength);

    // 2. Narrow Ø8 slot down to Z 10 around [10, 12] + wide shank (Ø12) -> Shank ReachRefusal.
    let narrow = pocket_and_drilled_stock(40., 10., &[(9.5, 12., 10.5, 12.)], &[[10., 12.]], 1.5);
    let mut wide_shank = tap_tool();
    wide_shank.cutter.shank_diameter_mm = 12.;
    wide_shank.stickout_mm = 45.;
    wide_shank.gauge_length_mm = 60.;
    wide_shank.holders[0].z_min_mm = 45.;
    wide_shank.holders[0].z_max_mm = 60.;
    wide_shank.holders[0].radius_min_mm = 6.;
    wide_shank.holders[0].radius_max_mm = 6.;
    let mut narrow_op = operation();
    narrow_op.centers_mm = vec![[10., 12.]];
    narrow_op.depth_z_mm = 2.;
    narrow_op.clearance_z_mm = 42.;
    narrow_op.retract_z_mm = None;
    narrow_op.feed_z_mm = Some(41.);
    let err = TappingPlan::prepare_with_stock(
        narrow_op,
        &wide_shank,
        &narrow,
        [0., 0., 42.],
        1,
        &cancel,
    )
    .err()
    .unwrap();
    let refusal =
        ReachRefusal::parse(&err).unwrap_or_else(|| panic!("expected shank ReachRefusal, got: {err}"));
    assert_eq!(refusal.limit, ReachLimit::Shank);

    // 3. Wide holder collides with pocket wall during rapid descent to feed_z_mm = 11.
    let wide_holder_stock =
        pocket_and_drilled_stock(40., 10., &[(6., 8., 14., 16.)], &[[10., 12.]], 1.5);
    let mut wide_holder = tap_tool();
    wide_holder.stickout_mm = 15.;
    wide_holder.gauge_length_mm = 60.;
    wide_holder.holders[0].z_min_mm = 15.;
    wide_holder.holders[0].z_max_mm = 60.;
    wide_holder.holders[0].radius_min_mm = 10.;
    wide_holder.holders[0].radius_max_mm = 10.;
    let mut holder_op = operation();
    holder_op.centers_mm = vec![[10., 12.]];
    holder_op.depth_z_mm = 2.;
    holder_op.clearance_z_mm = 42.;
    holder_op.retract_z_mm = None;
    holder_op.feed_z_mm = Some(11.);
    let err = TappingPlan::prepare_with_stock(
        holder_op,
        &wide_holder,
        &wide_holder_stock,
        [0., 0., 42.],
        1,
        &cancel,
    )
    .err()
    .unwrap();
    assert!(
        err.contains("feed_z_mm") && err.contains("holder section 0"),
        "{err}"
    );

    // 4. Two separate pockets leaving an uncut wall between them: low retract_z_mm refuses, None clears over wall.
    let two_pockets = pocket_and_drilled_stock(
        40.,
        10.,
        &[(8., 10., 12., 14.), (26., 10., 30., 14.)],
        &[[10., 12.], [28., 12.]],
        0.5,
    );
    let mut wall_op = operation();
    wall_op.depth_z_mm = 2.;
    wall_op.clearance_z_mm = 42.;
    wall_op.retract_z_mm = Some(15.);
    wall_op.feed_z_mm = Some(11.);
    let wall_err = TappingPlan::prepare_with_stock(
        wall_op.clone(),
        &tap_tool(),
        &two_pockets,
        [0., 0., 42.],
        1,
        &cancel,
    )
    .err()
    .unwrap();
    assert!(wall_err.contains("retract_z_mm"), "{wall_err}");

    wall_op.retract_z_mm = None;
    let plan = TappingPlan::prepare_with_stock(
        wall_op,
        &tap_tool(),
        &two_pockets,
        [0., 0., 42.],
        1,
        &cancel,
    );
    assert!(plan.is_ok(), "unexpected error: {:?}", plan.err());
}

#[test]
fn retry_after_cancelling_a_tap_reach_check_keeps_the_downstroke() {
    let tool = tap_tool();
    let mut stock = drilled(2.);
    let mut plan = TappingPlan::prepare_with_stock(
        operation(), &tool, &stock, [0., 0., 12.], 1, &|| false,
    ).unwrap();
    let mut id = 0;
    loop {
        let m = plan.next_motion_with_stock(&stock, &|| false).unwrap().unwrap();
        id += 1;
        assert_eq!(m.id, id);
        commit(&mut stock, &tool, &m);
        if m.curve.end() == [10., 12., 10.5] { break; }
    }
    let calls = std::cell::Cell::new(0);
    let error = plan.next_motion_with_stock(&stock, &|| {
        calls.set(calls.get() + 1);
        calls.get() > 1
    }).unwrap_err();
    assert!(error.contains("reach check cancelled"), "{error}");
    let m = plan.next_motion_with_stock(&stock, &|| false).unwrap().unwrap();
    assert_eq!(m.id, id + 1);
    assert_eq!(m.kind, MoveKind::Tap);
    assert_eq!(m.curve.start(), [10., 12., 10.5]);
    assert_eq!(m.curve.end(), [10., 12., 5.]);
}

#[test]
fn cleared_stock_cannot_reverse_or_collapse_the_tapping_stroke() {
    let stock = pocket_and_drilled_stock(40., 10., &[(6., 8., 32., 16.)], &[[10., 12.], [28., 12.]], 1.5);
    for feed in [11., 12.] {
        let mut op = operation();
        op.depth_z_mm = 12.;
        op.feed_z_mm = Some(feed);
        op.retract_z_mm = None;
        op.clearance_z_mm = 42.;
        let err = TappingPlan::prepare_with_stock(op, &tap_tool(), &stock, [0., 0., 42.], 1, &|| false).err().unwrap();
        assert!(err.contains("feed_z_mm") && err.contains("depth_z_mm"), "{err}");
    }
}

#[test]
fn an_unrelated_stock_at_the_same_generation_must_prove_tapping_clearance() {
    let clear = pocket_and_drilled_stock(40., 12., &[(6., 8., 32., 16.)], &[[10., 12.], [28., 12.]], 1.5);
    let mut op = operation();
    op.clearance_z_mm = 42.;
    op.feed_z_mm = Some(13.);
    op.retract_z_mm = Some(14.);
    let mut plan = TappingPlan::prepare_with_stock(op, &tap_tool(), &clear, [0., 0., 42.], 1, &|| false).unwrap();
    let mut changed = clear.snapshot();
    changed.cells.fill(camlib::stock::HeightBounds { lower_mm: 40., upper_mm: 40. });
    let blocked = Stock::from_snapshot(changed).unwrap();
    let err = plan.next_motion_with_stock(&blocked, &|| false).unwrap_err();
    assert!(err.contains("thread length"), "{err}");
    let equivalent = Stock::from_snapshot(clear.snapshot()).unwrap();
    let first = plan.next_motion_with_stock(&equivalent, &|| false).unwrap().unwrap();
    assert_eq!(first.id, 1);
}

// #32: with `peck_mm` each hole is tapped in whole strokes from the R plane
// and back, each one peck deeper from the stock top, the last to depth.
#[test]
fn peck_tapping_makes_whole_strokes_one_peck_deeper_each() {
    let top = fixture().stock.height().unwrap().max_mm[2];
    let mut stock = drilled(2.);
    let mut op = operation();
    op.peck_mm = Some(2.);
    let (motions, plan) = run_op(&mut stock, op).unwrap();
    let taps: Vec<_> = motions.iter().filter(|m| m.kind == MoveKind::Tap).collect();
    let mut bottoms = vec![];
    for pair in taps.chunks(2) {
        let (down, up) = (&pair[0], &pair[1]);
        assert_eq!(down.curve.start()[2], 10.5);
        assert_eq!(up.curve.start(), down.curve.end());
        assert_eq!(up.curve.end(), down.curve.start());
        assert_eq!(down.feed_mm_min, Some(400.));
        assert_eq!(up.feed_mm_min, Some(400.));
        bottoms.push(down.curve.end()[2]);
    }
    let mut expected = vec![];
    let mut z = top;
    while z - 2. > 5. + 1e-9 {
        z -= 2.;
        expected.push(z);
    }
    expected.push(5.);
    assert!(expected.len() > 1);
    assert_eq!(bottoms, [expected.clone(), expected.clone()].concat());
    assert_eq!(plan.report().strokes, Some(2 * expected.len()));
    assert_eq!(plan.report().completed_holes, 2);
    // Without it: one stroke a hole, and no stroke count in the report.
    let (motions, plan) = run(&mut drilled(2.)).unwrap();
    assert_eq!(motions.iter().filter(|m| m.kind == MoveKind::Tap).count(), 4);
    assert_eq!(plan.report().strokes, None);
    // Refused: a peck that is not positive.
    let mut bad = operation();
    bad.peck_mm = Some(0.);
    assert!(run_op(&mut drilled(2.), bad).err().unwrap().contains("peck_mm"));
}
