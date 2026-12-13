(function () {
  "use strict";

  var viewport = document.getElementById("jetrover-viewport");
  var canvas = document.getElementById("jetrover-canvas");
  if (!viewport || !canvas || !canvas.getContext) return;
  var ctx = canvas.getContext("2d");
  var avatarImg = viewport.parentElement
    ? viewport.parentElement.querySelector(".logo img")
    : null;

  // The plain photo underneath stays fully visible by default (it's the
  // always-correct fallback). While the canvas is actively drawing a
  // smaller/rotated card, the rest of that photo would otherwise bleed
  // through the canvas's transparent background and look like a second,
  // static copy of the picture overlapping the animated one — so hide it
  // for as long as the canvas is in control, and bring it back the moment
  // the canvas fades out.
  function setOverlayActive(active) {
    if (avatarImg) avatarImg.style.opacity = active ? "0" : "";
  }

  // On a narrow screen, the arm+operator half of the scene is laid out
  // more compactly (shorter arm, closer/smaller operator) so the grown
  // window can be narrower too — but the card itself (CARD_W/H/X/Y below)
  // is never scaled by this, so the picture is always the same size.
  // Keep this breakpoint equal to jetrover-reveal.css's own, and keep
  // LOGICAL_W/H here equal to that stylesheet's compact viewport size, so
  // the canvas's logical-to-CSS-pixel scale stays exactly 1:1 always.
  var compact =
    window.matchMedia && window.matchMedia("(max-width: 768px)").matches;
  // Same ratio as the link-length shrink above, applied to stroke widths
  // and joint/LED radii so the compact arm doesn't look disproportionately
  // chunky next to its own shorter links.
  var SCENE_SCALE = compact ? 0.68 : 1;

  // Visual-bulk-only scale for the robot arm (stroke widths, joint/base
  // radii, gripper) and a size-up for the human operator, so the two
  // figures read at a believable relative scale — kept separate from
  // LENGTH_SCALE below, which actually shrinks the arm's reach.
  var ROBOT_SCALE = 1;
  var HUMAN_SCALE = 1.2;
  // Shrinks the arm's own link lengths (and, to match, how far BASE sits
  // from the card) so the arm is shorter end-to-end, not just thinner.
  // Applied as a uniform scale of the whole arm's footprint around the
  // fixed ARM_ANCHOR point (where the gripper must land on the card): both
  // the link lengths and the base-to-target distance scale by the same
  // factor, so solveIK's solution (which only depends on the ratio
  // d/(L1+L2)) is unchanged — the arm just moves bodily closer to the card.
  var LENGTH_SCALE = 0.72;

  // LOGICAL_H has enough headroom below BASE for the tucked/parked pose's
  // elbow, its lowest point, so the full arm is always inside the canvas
  // instead of being cut off by the bottom edge.
  var LOGICAL_W = compact ? 232 : 340,
    LOGICAL_H = compact ? 212 : 310;

  // Colors sampled from an actual photo of the JetRover arm (the "Initial
  // Frame" inset in SINRG/world-models/cosmos-JetRover's safety-architecture
  // diagram): the plate links and joint blocks are painted green, with
  // black cables, bolt-pattern servo faces, and a black end-effector
  // mounting bracket.
  var ARM_GREEN = "#4a9a34";
  var SERVO_BLACK = "#0a0a0c";
  var ALUMINIUM = "#b8bdc4";
  var ROBOT_GREEN = "#1f9e47";

  var PHOTO_RATIO = 568 / 996;
  var CARD_W = 50,
    CARD_H = CARD_W / PHOTO_RATIO;
  var CARD_X = 25,
    CARD_Y = 44;
  // The fixed point on the card where the gripper pinches — independent
  // of the arm's own scale, since the card's size/position never changes.
  var ARM_ANCHOR_X = CARD_X;
  var ARM_ANCHOR_Y = CARD_Y + CARD_H / 2 - 8;

  // Link proportions from the real JetRover arm (URDF + the Unity CAD twin
  // in teleoperation/unity): two 0.13m links, a ~0.053m wrist stub, then a
  // parallel-jaw gripper. BASE is pulled in toward ARM_ANCHOR by
  // LENGTH_SCALE so the whole arm shrinks toward the card instead of just
  // thinning in place.
  var BASE = compact
    ? {
        x: ARM_ANCHOR_X + (119 - ARM_ANCHOR_X) * LENGTH_SCALE,
        y: ARM_ANCHOR_Y + (136 - ARM_ANCHOR_Y) * LENGTH_SCALE,
      }
    : {
        x: ARM_ANCHOR_X + (175 - ARM_ANCHOR_X) * LENGTH_SCALE,
        y: ARM_ANCHOR_Y + (200 - ARM_ANCHOR_Y) * LENGTH_SCALE,
      };
  var L1 = (compact ? 65 : 95) * LENGTH_SCALE,
    L2 = (compact ? 65 : 95) * LENGTH_SCALE,
    L3 = (compact ? 19 : 28) * LENGTH_SCALE,
    L4 = (compact ? 26 : 38) * LENGTH_SCALE;

  // The operator: a small cartoon figure wearing an XR headset and
  // controlling the arm with a bare-hand pinch gesture (the real rig is a
  // Samsung Galaxy XR headset with hand tracking, no handheld controller).
  // Purely decorative, not kinematically linked to the robot beyond a
  // shared "reach" progress and the wrist's flourish/spin angles.
  var OP_HEAD = compact
    ? { x: 204, y: 79, r: 10 * HUMAN_SCALE }
    : { x: 300, y: 116, r: 15 * HUMAN_SCALE };
  var OP_TORSO = compact
    ? {
        x: 201,
        y: 118,
        w: 31 * HUMAN_SCALE,
        h: 42 * HUMAN_SCALE,
        r: 7 * HUMAN_SCALE,
      }
    : {
        x: 296,
        y: 173,
        w: 46 * HUMAN_SCALE,
        h: 62 * HUMAN_SCALE,
        r: 11 * HUMAN_SCALE,
      };
  // The shoulder sits a little inside the torso's own side (its left
  // edge), below the sharp curve of its rounded top-left corner, so the
  // arm's round line-cap overlaps the body outline there and the two
  // read as one connected limb instead of a stick floating beside it.
  var OP_SHOULDER = compact
    ? { x: OP_TORSO.x - OP_TORSO.w / 2 + 2, y: OP_TORSO.y - OP_TORSO.h / 2 + 6 }
    : { x: OP_TORSO.x - OP_TORSO.w / 2 + 2, y: OP_TORSO.y - OP_TORSO.h / 2 + 10 };
  // The upper arm hangs straight down at a fixed angle by the operator's
  // side the whole time (elbow always down, by the torso). Only the
  // forearm moves, and only gently — hanging straight down at rest, bent
  // a modest amount toward the person's own right once active — the same
  // single-angle lerp-driven swing the robot's own joints use, just one
  // segment instead of three.
  var OP_UPPER_LEN = (compact ? 14 : 20) * HUMAN_SCALE;
  var OP_FORE_LEN = (compact ? 15 : 22) * HUMAN_SCALE;
  var OP_UPPER_DIR = Math.PI / 2;
  var OP_FORE_REST = Math.PI / 2;
  var OP_FORE_ACTIVE = (-20 * Math.PI) / 180;

  var photo = new Image();
  var photoReady = false;
  var lastRenderedMs = 0;
  photo.onload = function () {
    photoReady = true;
    if (!autoplay || reduceMotion) {
      fitCanvas();
      render(poseAt(lastRenderedMs));
    }
  };
  photo.src = "assets/img/seaqueue.png";

  function clamp(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
  }
  function lerp(a, b, t) {
    return a + (b - a) * t;
  }
  function easeInOut(t) {
    return t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
  }

  // Standard planar 2-link inverse kinematics.
  function solveIK(targetX, targetY, elbowSign) {
    var dx = targetX - BASE.x,
      dy = targetY - BASE.y;
    var d = clamp(Math.hypot(dx, dy), Math.abs(L1 - L2) + 1, L1 + L2 - 1);
    var cosT2 = clamp((d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1);
    var theta2 = elbowSign * Math.acos(cosT2);
    var theta1 =
      Math.atan2(dy, dx) -
      Math.atan2(L2 * Math.sin(theta2), L1 + L2 * Math.cos(theta2));
    return [theta1, theta2];
  }

  // HOLD: the gripper pinches the card near its bottom edge, approaching
  // from below with the forearm pointing straight up ("facing up"). The
  // card itself still flips in place (drawCard, around its own fixed
  // CARD_X/CARD_Y), while the gripper spins in sync at this fixed point.
  var GRIP_X = ARM_ANCHOR_X;
  var GRIP_Y = ARM_ANCHOR_Y;
  var FINAL_DIR = -Math.PI / 2;
  var ik = solveIK(
    GRIP_X - (L3 + L4) * Math.cos(FINAL_DIR),
    GRIP_Y - (L3 + L4) * Math.sin(FINAL_DIR),
    1
  );
  var HOLD = { t1: ik[0], t2: ik[1], t3: FINAL_DIR - (ik[0] + ik[1]), grip: 0 };
  var PARKED = { t1: 1.25, t2: 2.35, t3: -0.2, grip: 0.1 };

  // Slowed down from the original pacing per feedback that the sequence
  // read as too quick to follow; relative phase proportions are unchanged.
  var SLOWDOWN = 1.6;
  var PHASES = [
    { name: "park", dur: 350 },
    { name: "approach", dur: 750 },
    { name: "grip", dur: 220 },
    { name: "prehold", dur: 120 },
    { name: "flip", dur: 950 },
    { name: "posthold", dur: 260 },
    { name: "release", dur: 220 },
    { name: "retract", dur: 750 },
  ].map(function (ph) {
    return { name: ph.name, dur: Math.round(ph.dur * SLOWDOWN) };
  });
  var TOTAL = PHASES.reduce(function (s, p) {
    return s + p.dur;
  }, 0);

  // The viewport grows out of the nav logo's small oval starting at
  // VIEWPORT_GROW_START and takes VIEWPORT_GROW_DUR ms, matching the CSS
  // transition's own duration (kept in sync with updateViewportClass
  // below). The card's own drawn corner radius is kept in lockstep with
  // the viewport's CSS radius throughout (a 25px stadium that contains the
  // resting 25/44 oval, settling at the same 32px the grown viewport uses)
  // so the two clip shapes never disagree and show a mismatched,
  // "extra-rounded" corner where they overlap at the canvas's own
  // top-left origin.
  var CARD_R_REST = 25;
  var CARD_R_PLAYING = 32;
  var VIEWPORT_GROW_START = 300 * SLOWDOWN;
  var VIEWPORT_GROW_DUR = 450;
  var VIEWPORT_SHRINK_OFFSET = 100 * SLOWDOWN;
  var VIEWPORT_SHRINK_DUR = 450;
  var VIEWPORT_DONE_DELAY = 420 * SLOWDOWN;

  function cardRadiusAt(elapsed) {
    if (!autoplay) return CARD_R_PLAYING;
    var shrinkStart = TOTAL - VIEWPORT_SHRINK_OFFSET;
    if (elapsed <= VIEWPORT_GROW_START) return CARD_R_REST;
    if (elapsed < shrinkStart) {
      var p = clamp(
        (elapsed - VIEWPORT_GROW_START) / VIEWPORT_GROW_DUR,
        0,
        1
      );
      return lerp(CARD_R_REST, CARD_R_PLAYING, easeInOut(p));
    }
    var p2 = clamp((elapsed - shrinkStart) / VIEWPORT_SHRINK_DUR, 0, 1);
    return lerp(CARD_R_PLAYING, CARD_R_REST, easeInOut(p2));
  }

  function poseAt(elapsed) {
    var pose = {
      t1: PARKED.t1,
      t2: PARKED.t2,
      t3: PARKED.t3,
      grip: PARKED.grip,
      card: 0,
      reach: 0,
      settle: 0,
      spin: 0,
      cardRadius: cardRadiusAt(elapsed),
    };
    if (elapsed >= TOTAL) {
      pose.card = 1;
      pose.spin = Math.PI;
      return pose;
    }
    var acc = 0;
    for (var i = 0; i < PHASES.length; i++) {
      var ph = PHASES[i];
      if (elapsed <= acc + ph.dur) {
        var p = clamp((elapsed - acc) / ph.dur, 0, 1);
        var ep = easeInOut(p);
        switch (ph.name) {
          case "park":
            pose.card = 0;
            pose.reach = 0;
            break;
          case "approach":
            pose.t1 = lerp(PARKED.t1, HOLD.t1, ep);
            pose.t2 = lerp(PARKED.t2, HOLD.t2, ep);
            pose.t3 = lerp(PARKED.t3, HOLD.t3, ep);
            pose.grip = lerp(PARKED.grip, 1, ep);
            pose.card = 0;
            pose.reach = ep;
            break;
          case "grip":
            pose.t1 = HOLD.t1;
            pose.t2 = HOLD.t2;
            pose.t3 = HOLD.t3;
            pose.grip = lerp(1, 0.12, ep);
            pose.card = 0;
            pose.reach = 1;
            break;
          case "prehold":
            pose.t1 = HOLD.t1;
            pose.t2 = HOLD.t2;
            pose.t3 = HOLD.t3;
            pose.grip = 0.12;
            pose.card = 0;
            pose.reach = 1;
            break;
          case "flip":
            pose.t1 = HOLD.t1;
            pose.t2 = HOLD.t2;
            pose.t3 = HOLD.t3;
            pose.grip = 0.12;
            pose.card = ep;
            // The pinch point stays fixed; only the gripper itself spins a
            // half-turn in place, in the same direction the card's own
            // flip reads as turning, so the two feel driven together.
            pose.spin = ep * Math.PI;
            pose.reach = 1;
            break;
          case "posthold":
            pose.t1 = HOLD.t1;
            pose.t2 = HOLD.t2;
            pose.t3 = HOLD.t3;
            pose.grip = 0.12;
            pose.card = 1;
            pose.reach = 1;
            pose.spin = Math.PI;
            // A brief damped wobble as the card "settles" after the flip,
            // instead of snapping to a dead stop.
            pose.settle = 0.07 * Math.sin(p * Math.PI * 2.5) * (1 - p);
            break;
          case "release":
            pose.t1 = HOLD.t1;
            pose.t2 = HOLD.t2;
            pose.t3 = HOLD.t3;
            pose.grip = lerp(0.12, 1, ep);
            pose.card = 1;
            pose.reach = 1;
            pose.spin = Math.PI;
            break;
          case "retract":
            pose.t1 = lerp(HOLD.t1, PARKED.t1, ep);
            pose.t2 = lerp(HOLD.t2, PARKED.t2, ep);
            pose.t3 = lerp(HOLD.t3, PARKED.t3, ep);
            pose.grip = lerp(1, PARKED.grip, ep);
            pose.card = 1;
            pose.reach = 1 - ep;
            pose.spin = lerp(Math.PI, 0, ep);
            break;
        }
        return pose;
      }
      acc += ph.dur;
    }
    return pose;
  }

  function computeJoints(t1, t2, t3) {
    var shoulder = BASE;
    var elbow = {
      x: shoulder.x + L1 * Math.cos(t1),
      y: shoulder.y + L1 * Math.sin(t1),
    };
    var wrist = {
      x: elbow.x + L2 * Math.cos(t1 + t2),
      y: elbow.y + L2 * Math.sin(t1 + t2),
    };
    var dir3 = t1 + t2 + t3;
    var wristTip = {
      x: wrist.x + L3 * Math.cos(dir3),
      y: wrist.y + L3 * Math.sin(dir3),
    };
    var fingertip = {
      x: wristTip.x + L4 * Math.cos(dir3),
      y: wristTip.y + L4 * Math.sin(dir3),
    };
    return {
      shoulder: shoulder,
      elbow: elbow,
      wrist: wrist,
      wristTip: wristTip,
      fingertip: fingertip,
      dir3: dir3,
    };
  }

  function roundedRectPath(x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  }

  function drawCard(progress, settle, radius) {
    var scaleX = Math.cos(progress * Math.PI) + (progress >= 1 ? settle : 0);
    var showFront = progress > 0.5;
    ctx.save();
    ctx.translate(CARD_X, CARD_Y);
    ctx.scale(Math.max(Math.abs(scaleX), 0.03), 1);
    roundedRectPath(-CARD_W / 2, -CARD_H / 2, CARD_W, CARD_H, radius);
    ctx.save();
    ctx.clip();
    if (showFront && photoReady) {
      ctx.drawImage(photo, -CARD_W / 2, -CARD_H / 2, CARD_W, CARD_H);
    } else {
      // The back: a plain card, no text.
      ctx.fillStyle = "#151a2c";
      ctx.fillRect(-CARD_W / 2, -CARD_H / 2, CARD_W, CARD_H);
      ctx.strokeStyle = "rgba(241,244,255,0.3)";
      ctx.lineWidth = 1.5;
      ctx.strokeRect(
        -CARD_W / 2 + 4,
        -CARD_H / 2 + 4,
        CARD_W - 8,
        CARD_H - 8
      );
    }
    ctx.restore();
    ctx.lineWidth = 2;
    ctx.strokeStyle = "rgba(0,0,0,0.25)";
    ctx.stroke();
    ctx.restore();
  }

  function drawLink(a, b, width, color) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();
  }

  // A link drawn as the real arm's own flat bracket: two parallel green
  // plates running either side of the centerline between two joints, each
  // with a couple of bolt dots, instead of one thick rounded line — the
  // real JetRover's links are U-channel sheet-metal brackets. A zigzag
  // truss brace ties the two rails together along the link's length
  // (like real scaffolding), so the link reads as one connected structure
  // instead of two fully hollow floating rails, without fully filling
  // the gap.
  function drawPlateLink(a, b, plateW, color) {
    var dx = b.x - a.x,
      dy = b.y - a.y;
    var len = Math.hypot(dx, dy) || 1;
    var ux = dx / len,
      uy = dy / len;
    var px = -uy,
      py = ux;
    var gap = plateW * 1.05;
    var thick = plateW * 0.4;
    var inset = plateW * 0.35;
    var webHalf = gap / 2;
    var segments = Math.max(3, Math.round(len / (plateW * 1.1)));
    var tStart = inset / len,
      tEnd = 1 - inset / len;
    ctx.strokeStyle = color;
    ctx.lineWidth = thick * 0.38;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    for (var i = 0; i <= segments; i++) {
      var t = tStart + (i / segments) * (tEnd - tStart);
      var cx = a.x + dx * t,
        cy = a.y + dy * t;
      var side = i % 2 === 0 ? 1 : -1;
      var zx = cx + px * webHalf * side,
        zy = cy + py * webHalf * side;
      if (i === 0) ctx.moveTo(zx, zy);
      else ctx.lineTo(zx, zy);
    }
    ctx.stroke();

    // Each rail's ends flare out from the joint's own center point to the
    // rail's full offset over a short taper, like a pipe curving into a
    // fitting, instead of a straight run cut off flat right at the joint
    // — the part nearest the joint is covered by the joint's own graphic
    // (drawn afterward), so only the smoothly-widening tail shows.
    var taper = Math.min(len * 0.3, plateW * 1.3);
    [-1, 1].forEach(function (side) {
      var offx = px * (gap / 2 + thick / 2) * side,
        offy = py * (gap / 2 + thick / 2) * side;
      var aFullX = a.x + ux * taper + offx,
        aFullY = a.y + uy * taper + offy;
      var bFullX = b.x - ux * taper + offx,
        bFullY = b.y - uy * taper + offy;
      var aCtrlX = a.x + ux * taper * 0.55 + offx,
        aCtrlY = a.y + uy * taper * 0.55 + offy;
      var bCtrlX = b.x - ux * taper * 0.55 + offx,
        bCtrlY = b.y - uy * taper * 0.55 + offy;
      ctx.strokeStyle = color;
      ctx.lineWidth = thick;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.quadraticCurveTo(aCtrlX, aCtrlY, aFullX, aFullY);
      ctx.lineTo(bFullX, bFullY);
      ctx.quadraticCurveTo(bCtrlX, bCtrlY, b.x, b.y);
      ctx.stroke();
      ctx.fillStyle = ALUMINIUM;
      [0.15, 0.85].forEach(function (t) {
        var dxp = bFullX - aFullX,
          dyp = bFullY - aFullY;
        ctx.beginPath();
        ctx.arc(
          aFullX + dxp * t,
          aFullY + dyp * t,
          thick * 0.17,
          0,
          Math.PI * 2
        );
        ctx.fill();
      });
    });
  }

  // The elbow joint: per the real arm's own elbow, a green bolted flange
  // (not a black servo disc) bridges both adjacent plate links, with the
  // motor's black housing mostly hidden behind it, peeking out just on
  // the shoulder side. Round and green rather than a rotated black box
  // because the elbow has two adjacent links meeting at a bend — a box
  // oriented to only one of them left the other's plates poking past it,
  // and a green disc has no "wrong" orientation, so it always covers
  // both cleanly, with any residual seam hidden by the matching color.
  function drawRoundJoint(p, dirIn, plateW) {
    var R = plateW * 0.85;

    ctx.save();
    ctx.translate(
      p.x - Math.cos(dirIn) * R * 0.3,
      p.y - Math.sin(dirIn) * R * 0.3
    );
    ctx.rotate(dirIn);
    var bw = plateW * 0.5,
      bh = plateW * 1;
    ctx.fillStyle = SERVO_BLACK;
    roundedRectPath(-bw / 2, -bh / 2, bw, bh, Math.min(bw, bh) * 0.2);
    ctx.fill();
    ctx.fillStyle = "#d8dadd";
    roundedRectPath(-bw * 0.32, -bh * 0.15, bw * 0.6, bh * 0.22, 1);
    ctx.fill();
    ctx.restore();

    ctx.fillStyle = ARM_GREEN;
    ctx.beginPath();
    ctx.arc(p.x, p.y, R, 0, Math.PI * 2);
    ctx.fill();
    var boltR = R * 0.55,
      boltCount = 7;
    ctx.fillStyle = "#17351b";
    for (var i = 0; i < boltCount; i++) {
      var a = (i / boltCount) * Math.PI * 2;
      ctx.beginPath();
      ctx.arc(
        p.x + Math.cos(a) * boltR,
        p.y + Math.sin(a) * boltR,
        R * 0.09,
        0,
        Math.PI * 2
      );
      ctx.fill();
    }
    ctx.beginPath();
    ctx.arc(p.x, p.y, R * 0.14, 0, Math.PI * 2);
    ctx.fill();
  }

  // The wrist joint: a dark rounded box oriented along the arm at that
  // point, with a small lighter label-sticker accent — like the real
  // arm's own motor blocks, square rather than a round pivot disc. Only
  // one plate link is adjacent here, so a single oriented box (unlike at
  // the elbow) always fits cleanly.
  function drawServoJoint(p, dir, w, h) {
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(dir);
    var r = Math.min(w, h) * 0.22;
    ctx.fillStyle = SERVO_BLACK;
    roundedRectPath(-w / 2, -h / 2, w, h, r);
    ctx.fill();
    ctx.fillStyle = "#3d4046";
    roundedRectPath(-w * 0.32, -h * 0.3, w * 0.5, h * 0.22, r * 0.4);
    ctx.fill();
    ctx.restore();
  }

  // A loose black cable, looping through the open web between the link's
  // own two truss rails (drawn afterward by drawPlateLink) rather than
  // beside them, so it reads as routed inside the real arm's own bracket
  // instead of a line laid overtop. Its bow is kept well inside the
  // rails' own inner edge (a function of plateW, the same width passed
  // to drawPlateLink for this link) so the solid rails never cover it;
  // only the thin zigzag truss brace crosses it here and there, letting
  // it show a little between the scaffolding instead of being hidden.
  function drawCable(a, b, plateW) {
    var mx = (a.x + b.x) / 2,
      my = (a.y + b.y) / 2;
    var dx = b.x - a.x,
      dy = b.y - a.y;
    var len = Math.hypot(dx, dy) || 1;
    var bow = Math.min(len * 0.3, plateW * 0.8);
    var cx = mx + (-dy / len) * bow;
    var cy = my + (dx / len) * bow;
    ctx.strokeStyle = "#202327";
    ctx.lineWidth = 2.5 * SCENE_SCALE;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.quadraticCurveTo(cx, cy, b.x, b.y);
    ctx.stroke();
  }

  // The real gripper (per reference photos of the actual end effector) is
  // an all-black geared housing driving two bent-paddle fingers — not
  // bare aluminium rods fanning from a single pivot. Each finger bows
  // outward at a knuckle partway down, with a pivot-bolt accent there,
  // the way the real linkage's own second bar does. The base (mounting
  // root) stays nearly fixed while the tip is what visibly opens and
  // closes with grip, matching how a real parallel-jaw gripper works —
  // the fixed mount, the moving grasp point.
  function drawGripper(j, grip, spin) {
    var perp = j.dir3 + Math.PI / 2 - (spin || 0);
    var baseSpread = 3 * ROBOT_SCALE;
    var tipSpread = (5 + grip * 15) * ROBOT_SCALE;
    var gearR = 6.5 * ROBOT_SCALE;

    // Round black gear-head housing at the wrist tip, with a ring of bolt
    // dots standing in for the real gripper's servo/gear disc.
    ctx.fillStyle = SERVO_BLACK;
    ctx.beginPath();
    ctx.arc(j.wristTip.x, j.wristTip.y, gearR, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#38393d";
    for (var i = 0; i < 8; i++) {
      var a = (i / 8) * Math.PI * 2;
      ctx.beginPath();
      ctx.arc(
        j.wristTip.x + Math.cos(a) * gearR * 0.65,
        j.wristTip.y + Math.sin(a) * gearR * 0.65,
        gearR * 0.14,
        0,
        Math.PI * 2
      );
      ctx.fill();
    }

    [-1, 1].forEach(function (side) {
      var bx = j.wristTip.x + Math.cos(perp) * baseSpread * side;
      var by = j.wristTip.y + Math.sin(perp) * baseSpread * side;
      var fx = j.fingertip.x + Math.cos(perp) * tipSpread * side;
      var fy = j.fingertip.y + Math.sin(perp) * tipSpread * side;
      var mx = (bx + fx) / 2 + Math.cos(perp) * 2.6 * ROBOT_SCALE * side;
      var my = (by + fy) / 2 + Math.sin(perp) * 2.6 * ROBOT_SCALE * side;

      ctx.strokeStyle = SERVO_BLACK;
      ctx.lineWidth = 6 * ROBOT_SCALE;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(bx, by);
      ctx.lineTo(mx, my);
      ctx.lineTo(fx, fy);
      ctx.stroke();

      // Pivot-bolt accent at the knuckle.
      ctx.fillStyle = ALUMINIUM;
      ctx.beginPath();
      ctx.arc(mx, my, 1.6 * ROBOT_SCALE, 0, Math.PI * 2);
      ctx.fill();

      // A small rubber pad at the very tip, as on the real gripper fingers.
      ctx.fillStyle = "#0a0a0a";
      ctx.beginPath();
      ctx.arc(fx, fy, 2.4 * ROBOT_SCALE, 0, Math.PI * 2);
      ctx.fill();

      // A marker on one finger only, so the gripper's spin is actually
      // perceivable on an otherwise symmetric pincer.
      if (side === 1) {
        ctx.fillStyle = "#49e0ff";
        ctx.beginPath();
        ctx.arc(mx, my, 1.6 * ROBOT_SCALE, 0, Math.PI * 2);
        ctx.fill();
      }
    });
  }

  // The reach-warning LED ring around the wrist roll joint: breathes gently
  // like the CAD's own status ring, a small sign of life at rest.
  function drawWristLed(j, breathe) {
    ctx.strokeStyle = ROBOT_GREEN;
    ctx.globalAlpha = 0.35 + 0.45 * breathe;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(j.wristTip.x, j.wristTip.y, 7 * ROBOT_SCALE, 0, Math.PI * 2);
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  function drawOperator(reach, flourish, spin) {
    // Upper arm: fixed, elbow hangs down by the torso the whole time.
    var elbow = {
      x: OP_SHOULDER.x + Math.cos(OP_UPPER_DIR) * OP_UPPER_LEN,
      y: OP_SHOULDER.y + Math.sin(OP_UPPER_DIR) * OP_UPPER_LEN,
    };
    // Forearm: swings from hanging straight down (rest) to flexed up
    // toward pinch height (active), the same reach progress driving the
    // robot's own approach.
    var foreDir = lerp(OP_FORE_REST, OP_FORE_ACTIVE, reach) + flourish * 0.5;
    var hand = {
      x: elbow.x + Math.cos(foreDir) * OP_FORE_LEN,
      y: elbow.y + Math.sin(foreDir) * OP_FORE_LEN,
    };

    // Torso: a navy quarter-zip pullover, the operator's actual sweater.
    ctx.fillStyle = "#223a56";
    roundedRectPath(
      OP_TORSO.x - OP_TORSO.w / 2,
      OP_TORSO.y - OP_TORSO.h / 2,
      OP_TORSO.w,
      OP_TORSO.h,
      OP_TORSO.r
    );
    ctx.fill();
    // The quarter-zip collar and zipper pull running down the chest.
    var zipTop = OP_TORSO.y - OP_TORSO.h / 2 + OP_TORSO.r * 0.3;
    var zipLen = OP_TORSO.h * 0.32;
    ctx.strokeStyle = "#162640";
    ctx.lineWidth = Math.max(1, 1.4 * HUMAN_SCALE);
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(OP_TORSO.x, zipTop);
    ctx.lineTo(OP_TORSO.x, zipTop + zipLen);
    ctx.stroke();
    ctx.fillStyle = "#9aa4b2";
    ctx.beginPath();
    ctx.arc(OP_TORSO.x, zipTop + zipLen, 1.1 * HUMAN_SCALE, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#1a2d47";
    roundedRectPath(
      OP_TORSO.x - OP_TORSO.w * 0.22,
      OP_TORSO.y - OP_TORSO.h / 2 - 1,
      OP_TORSO.w * 0.44,
      OP_TORSO.r * 1.1,
      OP_TORSO.r * 0.5
    );
    ctx.fill();

    // Controlling arm (upper arm + forearm, bent at the elbow), ending in
    // a bare hand — no handheld controller, the real rig is hand-tracked:
    // pinch with the right hand to drive the arm. Skin-toned throughout so
    // it always reads as a distinct limb against the torso's own color.
    // Drawn as one joined path (not two separate strokes) so the elbow
    // bend is a smooth, rounded join instead of two overlapping round
    // line-caps forming a ball at the joint.
    ctx.strokeStyle = "#e8b58c";
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.lineWidth = 10 * SCENE_SCALE * HUMAN_SCALE;
    ctx.beginPath();
    ctx.moveTo(OP_SHOULDER.x, OP_SHOULDER.y);
    ctx.lineTo(elbow.x, elbow.y);
    ctx.lineTo(hand.x, hand.y);
    ctx.stroke();

    // Hand: a short back-of-hand "stick" (the same role as the gripper's
    // own black wrist-to-fingertip link), then a closed fist — knuckles
    // facing forward — with the row of four knuckles showing and the
    // thumb tucked underneath, rather than a fanned-open hand.
    ctx.save();
    ctx.translate(hand.x, hand.y);
    ctx.rotate(foreDir);
    var hs = SCENE_SCALE * HUMAN_SCALE;
    var handAxisLen = 5 * hs;
    ctx.strokeStyle = "#e8b58c";
    ctx.lineCap = "round";
    ctx.lineWidth = 6 * hs;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(handAxisLen, 0);
    ctx.stroke();

    var handPerp = Math.PI / 2 - (spin || 0) * 0.5;
    var hcos = Math.cos(handPerp),
      hsin = Math.sin(handPerp);
    function handPt(forward, spread) {
      return { x: (forward + hcos * spread) * hs, y: hsin * spread * hs };
    }

    var fistA = handPt(1, -6),
      fistB = handPt(7, -5.5),
      fistC = handPt(7.5, 5.5),
      fistD = handPt(1, 6);
    ctx.fillStyle = "#e8b58c";
    ctx.beginPath();
    ctx.moveTo(fistA.x, fistA.y);
    ctx.lineTo(fistB.x, fistB.y);
    ctx.lineTo(fistC.x, fistC.y);
    ctx.lineTo(fistD.x, fistD.y);
    ctx.closePath();
    ctx.fill();

    // Four knuckle bumps along the forward-facing edge.
    ctx.fillStyle = "#e8b58c";
    [-4.5, -1.5, 1.5, 4.5].forEach(function (s) {
      var k = handPt(7.7, s);
      ctx.beginPath();
      ctx.arc(k.x, k.y, 2.6 * hs, 0, Math.PI * 2);
      ctx.fill();
    });

    // Creases between the knuckles.
    ctx.strokeStyle = "#cf9a6e";
    ctx.lineWidth = 1 * hs;
    [-3, 0, 3].forEach(function (s) {
      var ca = handPt(3, s),
        cb = handPt(7.6, s);
      ctx.beginPath();
      ctx.moveTo(ca.x, ca.y);
      ctx.lineTo(cb.x, cb.y);
      ctx.stroke();
    });

    // Thumb: a short tucked hint along the underside, mostly hidden.
    var thumbA = handPt(1, 5),
      thumbB = handPt(5, 6.5);
    ctx.strokeStyle = "#e8b58c";
    ctx.lineCap = "round";
    ctx.lineWidth = 3 * hs;
    ctx.beginPath();
    ctx.moveTo(thumbA.x, thumbA.y);
    ctx.lineTo(thumbB.x, thumbB.y);
    ctx.stroke();
    ctx.restore();

    // Head.
    ctx.fillStyle = "#e8b58c";
    ctx.beginPath();
    ctx.arc(OP_HEAD.x, OP_HEAD.y, OP_HEAD.r, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#2b2420";
    ctx.beginPath();
    ctx.arc(OP_HEAD.x, OP_HEAD.y - 4, OP_HEAD.r - 1, Math.PI, 0);
    ctx.fill();

    // A Galaxy XR-style headset: a light silver body band across the eye
    // line with a darker lens cutout beneath it (not slim glasses), and a
    // strap hinted over the top of the head.
    var visorY = OP_HEAD.y + 1;
    var visorHalfW = OP_HEAD.r + 2;
    ctx.strokeStyle = "#2a2e33";
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.arc(OP_HEAD.x, OP_HEAD.y, OP_HEAD.r + 1, Math.PI * 1.15, Math.PI * 1.85);
    ctx.stroke();
    ctx.fillStyle = "#cdd1d6";
    roundedRectPath(OP_HEAD.x - visorHalfW, visorY - 6, visorHalfW * 2, 13, 6);
    ctx.fill();
    ctx.fillStyle = "#17191c";
    roundedRectPath(
      OP_HEAD.x - visorHalfW + 2.5,
      visorY - 3,
      visorHalfW * 2 - 5,
      8,
      4
    );
    ctx.fill();
    ctx.fillStyle = "rgba(255,255,255,0.35)";
    roundedRectPath(OP_HEAD.x - visorHalfW + 4, visorY - 5, visorHalfW * 2 - 8, 1.6, 0.8);
    ctx.fill();
    ctx.fillStyle = "#0a0d11";
    ctx.beginPath();
    ctx.arc(OP_HEAD.x + visorHalfW - 3, visorY + 1, 1.6, 0, Math.PI * 2);
    ctx.fill();

    return hand;
  }

  function render(pose) {
    ctx.clearRect(0, 0, LOGICAL_W, LOGICAL_H);

    var now = performance.now();
    var breathe = 0.5 + 0.5 * Math.sin(now / 900);
    var j = computeJoints(pose.t1, pose.t2, pose.t3);
    var flourish = Math.sin(pose.spin || 0) * 0.3;

    drawOperator(pose.reach, flourish, pose.spin);

    // Base mount: a green turntable block with a silver bearing ring, like
    // the real arm's own base.
    ctx.fillStyle = ARM_GREEN;
    ctx.beginPath();
    ctx.arc(BASE.x, BASE.y, 13 * SCENE_SCALE * ROBOT_SCALE, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = ALUMINIUM;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(BASE.x, BASE.y, 9 * SCENE_SCALE * ROBOT_SCALE, 0, Math.PI * 2);
    ctx.stroke();
    ctx.fillStyle = SERVO_BLACK;
    ctx.beginPath();
    ctx.arc(BASE.x, BASE.y, 4 * SCENE_SCALE * ROBOT_SCALE, 0, Math.PI * 2);
    ctx.fill();

    var dir1 = Math.atan2(j.elbow.y - j.shoulder.y, j.elbow.x - j.shoulder.x);
    var dir2 = Math.atan2(j.wrist.y - j.elbow.y, j.wrist.x - j.elbow.x);

    drawCable(j.shoulder, j.elbow, 15 * SCENE_SCALE * ROBOT_SCALE);
    drawCable(j.elbow, j.wrist, 13 * SCENE_SCALE * ROBOT_SCALE);
    drawPlateLink(j.shoulder, j.elbow, 15 * SCENE_SCALE * ROBOT_SCALE, ARM_GREEN);
    drawRoundJoint(j.elbow, dir1, 15 * SCENE_SCALE * ROBOT_SCALE);
    drawPlateLink(j.elbow, j.wrist, 13 * SCENE_SCALE * ROBOT_SCALE, ARM_GREEN);
    drawServoJoint(
      j.wrist,
      dir2,
      13 * SCENE_SCALE * ROBOT_SCALE,
      16 * SCENE_SCALE * ROBOT_SCALE
    );
    drawLink(j.wrist, j.wristTip, 9 * SCENE_SCALE * ROBOT_SCALE, SERVO_BLACK);
    drawWristLed(j, breathe);

    drawCard(pose.card, pose.settle || 0, pose.cardRadius);
    drawGripper(j, pose.grip, pose.spin);
  }

  function fitCanvas() {
    var displayWidth = canvas.clientWidth || LOGICAL_W;
    var displayHeight = displayWidth * (LOGICAL_H / LOGICAL_W);
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    var pxW = Math.max(1, Math.round(displayWidth * dpr));
    var pxH = Math.max(1, Math.round(displayHeight * dpr));
    if (canvas.width !== pxW) canvas.width = pxW;
    if (canvas.height !== pxH) canvas.height = pxH;
    ctx.setTransform(pxW / LOGICAL_W, 0, 0, pxW / LOGICAL_W, 0, 0);
  }

  var reduceMotion =
    window.matchMedia &&
    window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  var startTime = null;
  var playingShown = false;
  var shrunkBack = false;
  var doneShown = false;

  function updateViewportClass(elapsed) {
    if (!playingShown && elapsed >= VIEWPORT_GROW_START) {
      viewport.classList.add("jetrover-playing");
      playingShown = true;
    }
    if (!shrunkBack && elapsed >= TOTAL - VIEWPORT_SHRINK_OFFSET) {
      viewport.classList.remove("jetrover-playing");
      shrunkBack = true;
    }
    if (!doneShown && elapsed >= TOTAL + VIEWPORT_DONE_DELAY) {
      viewport.classList.add("jetrover-done");
      setOverlayActive(false);
      doneShown = true;
    }
  }

  function frame(ts) {
    fitCanvas();
    if (startTime === null) startTime = ts;
    var elapsed = ts - startTime;
    updateViewportClass(elapsed);
    var pose;
    if (elapsed <= TOTAL) {
      pose = poseAt(elapsed);
    } else {
      pose = poseAt(TOTAL);
    }
    lastRenderedMs = elapsed;
    render(pose);
    if (!doneShown) requestAnimationFrame(frame);
  }

  // Exposed only so the animation can be screenshotted deterministically
  // at a given timestamp during development; unused at runtime otherwise.
  window.__jetroverRenderAt = function (ms) {
    lastRenderedMs = ms;
    fitCanvas();
    render(poseAt(ms));
  };

  // ?jetroverManual=1 skips autoplay and the corner-grow choreography, so
  // __jetroverRenderAt can drive a permanently full-size canvas for
  // development screenshots.
  var autoplay = !/[?&]jetroverManual=1\b/.test(location.search);

  if (!autoplay) {
    setOverlayActive(true);
    viewport.classList.add("jetrover-playing");
    fitCanvas();
    render(poseAt(0));
  } else if (reduceMotion) {
    // No motion at all: leave the plain avatar image showing underneath.
    viewport.classList.add("jetrover-done");
  } else {
    setOverlayActive(true);
    requestAnimationFrame(frame);
  }
})();
