import 'dart:math' as math;
import 'dart:ui';

import 'intro_particles.dart';

const double _deg = math.pi / 180;
const Color _ink = Color(0xFF010001);

/// Where the passing dragon is at a given time (mutable, reused every frame).
class PassState {
  double u = 0;
  double x = 0;
  double y = 0;
  double reach = 0;
  double rot = 0;

  void update(double t, double w, double unit) {
    u = clamp01((t - kPass0) / (kPass1 - kPass0));
    final e = smooth(u);
    x = lerp(-0.75 * w, 1.55 * w + 0.9 * unit, e);
    y = lerp(-0.42 * unit, -0.3 * unit, e);
    // the downstroke happens right overhead
    reach = 0.5 + 0.42 * math.sin(math.pi * math.min(1, u * 1.1));
    rot = lerp(14, 4, e) * _deg;
  }

  bool get visible => u > 0 && u < 1;
}

/// The wing (a bat-wing plan seen from below, sized past the screen) and the body, painted once into
/// images. Bones are solid black, the membrane is thin enough for the light to glow through (thicker
/// near the bones and body), with veins, a ragged torn edge and holes. The tail is drawn live so it whips.
class IntroDragon {
  static const double _wk =
      0.6; // offscreen resolution relative to screen pixels

  // Bounds in span units: a is forward, s is span downward.
  static const double wa0 = -1.02, wa1 = 0.66, ws0 = -0.1, ws1 = 1.22;
  static const double ba0 = -1.2, ba1 = 0.55, bs0 = -0.5, bs1 = 0.36;

  static const List<Offset> _arm = [
    Offset(0, 0),
    Offset(-0.14, 0.26),
    Offset(0.12, 0.52),
  ];
  static const List<Offset> _tips = [
    Offset(0.55, 0.96),
    Offset(0.16, 1.12),
    Offset(-0.26, 1.04),
    Offset(-0.62, 0.76),
    Offset(-0.86, 0.38),
  ];
  static const Offset _root = Offset(-0.95, 0.06);

  Image? wing;
  Image? rim;
  Image? body;

  bool get ready => wing != null;

  void dispose() {
    wing?.dispose();
    rim?.dispose();
    body?.dispose();
    wing = rim = body = null;
  }

  void build(double unit) {
    dispose();
    final rnd = Lcg(1337);
    double rr(double a, double b) => rnd.range(a, b);
    final ph = List<double>.generate(6, (_) => rr(0, 6.28));
    double noise(double x) =>
        math.sin(x * 9 + ph[0]) * 0.5 +
        math.sin(x * 23 + ph[1]) * 0.3 +
        math.sin(x * 57 + ph[2]) * 0.2;
    final k = unit * _wk;

    // ----- wing -----
    final ww = ((wa1 - wa0) * k).ceil(), wh = ((ws1 - ws0) * k).ceil();
    final rec = PictureRecorder();
    final g = Canvas(rec);
    Offset pt(Offset o) => Offset((o.dx - wa0) * k, (o.dy - ws0) * k);
    final sh = pt(_arm[0]), el = pt(_arm[1]), wr = pt(_arm[2]);
    final tips = _tips.map(pt).toList();
    final root = pt(_root);

    // ragged trailing edge: sample each scallop and push it in and out with noise, plus a few torn notches
    final edge = <Offset>[];
    final panels = [...tips, root];
    var u = 0.0;
    for (var i = 1; i < panels.length; i++) {
      final a = panels[i - 1], b = panels[i];
      final m = Offset((a.dx + b.dx) / 2, (a.dy + b.dy) / 2);
      final c = Offset(lerp(m.dx, wr.dx, 0.32), lerp(m.dy, wr.dy, 0.32));
      final notch = rnd.next() < 0.6 ? rr(0.25, 0.75) : -1.0;
      final nd = rr(0.02, 0.05) * k;
      for (var j = 0; j <= 40; j++) {
        final t = j / 40, it = 1 - t;
        var x = it * it * a.dx + 2 * it * t * c.dx + t * t * b.dx;
        var y = it * it * a.dy + 2 * it * t * c.dy + t * t * b.dy;
        final dx = 2 * it * (c.dx - a.dx) + 2 * t * (b.dx - c.dx);
        final dy = 2 * it * (c.dy - a.dy) + 2 * t * (b.dy - c.dy);
        final l = math.sqrt(dx * dx + dy * dy);
        final len = l == 0 ? 1.0 : l;
        final nx = -dy / len,
            ny = dx / len; // normal (points into the membrane)
        var off = noise(u + t * 0.9) * 0.006 * k * math.sin(math.pi * t);
        if (notch > 0) {
          off +=
              math.max(0.0, 1 - (t - notch).abs() / 0.03) * nd; // V-shaped tear
        }
        x += nx * off;
        y += ny * off;
        edge.add(Offset(x, y));
      }
      u += 1;
    }

    // membrane: denser near the bones and body, thin and glowing toward the edge
    final membrane = Path()..moveTo(sh.dx, sh.dy);
    membrane.quadraticBezierTo(el.dx, el.dy - 0.04 * k, wr.dx, wr.dy);
    membrane.lineTo(tips[0].dx, tips[0].dy);
    for (final p in edge) {
      membrane.lineTo(p.dx, p.dy);
    }
    membrane.lineTo(root.dx, root.dy - 0.02 * k);
    membrane.close();
    // backlit membrane: black at the bones, the fire behind glowing through toward the thin edge
    final mg = Gradient.radial(
      wr,
      0.95 * k,
      const [
        Color(0xFC030105),
        Color(0xF70E0414),
        Color(0xF2280A34),
        Color(0xED4A1254),
      ],
      const [0, 0.4, 0.72, 1],
      TileMode.clamp,
      null,
      wr,
      0.05 * k,
    );
    g.drawPath(membrane, Paint()..shader = mg);

    // a darker band along the body and arm (thick skin at the root)
    g.save();
    g.clipPath(membrane);
    final bg = Gradient.linear(
      Offset(0, sh.dy),
      Offset(0, sh.dy + 0.35 * k),
      const [Color(0xE6010002), Color(0x00010002)],
    );
    g.drawRect(
      Rect.fromLTWH(0, 0, ww.toDouble(), wh.toDouble()),
      Paint()..shader = bg,
    );
    // holes worn through the thin membrane
    for (var i = 0; i < 6; i++) {
      final e = edge[(rr(0.1, 0.95) * edge.length).toInt()];
      final p = Offset(
        lerp(e.dx, wr.dx, rr(0.06, 0.2)),
        lerp(e.dy, wr.dy, rr(0.06, 0.2)),
      );
      final hr = rr(0.005, 0.016) * k;
      final hole = Path();
      for (var j = 0; j <= 14; j++) {
        final th = (j / 14) * math.pi * 2;
        final rad = hr * (1 + 0.35 * math.sin(th * 3 + i));
        final px = p.dx + math.cos(th) * rad * 1.5,
            py = p.dy + math.sin(th) * rad;
        if (j == 0) {
          hole.moveTo(px, py);
        } else {
          hole.lineTo(px, py);
        }
      }
      g.drawPath(
        hole,
        Paint()
          ..blendMode = BlendMode.dstOut
          ..color = Color.fromRGBO(0, 0, 0, rr(0.6, 0.95)),
      );
    }
    // veins: thin branching lines from each finger out into the membrane
    final vein = Paint()
      ..color = const Color.fromRGBO(2, 0, 4, 0.9)
      ..style = PaintingStyle.stroke
      ..strokeCap = StrokeCap.round;
    final fingers = <List<Offset>>[
      [sh, wr],
      ...tips.map((tp) => [wr, tp]),
    ];
    for (final f in fingers) {
      final f0 = f[0], f1 = f[1];
      for (var v = 0; v < 7; v++) {
        final t0 = rr(0.15, 0.9);
        var x = lerp(f0.dx, f1.dx, t0), y = lerp(f0.dy, f1.dy, t0);
        var ang =
            math.atan2(f1.dy - f0.dy, f1.dx - f0.dx) +
            (rnd.next() < 0.5 ? 1 : -1) * rr(0.5, 1.2);
        var w = rr(1.4, 2.4);
        for (var s = 0; s < 14; s++) {
          final len = rr(0.012, 0.026) * k;
          final nx = x + math.cos(ang) * len, ny = y + math.sin(ang) * len;
          vein.strokeWidth = w;
          g.drawLine(Offset(x, y), Offset(nx, ny), vein);
          x = nx;
          y = ny;
          ang += rr(-0.35, 0.35);
          w *= 0.88;
          if (rnd.next() < 0.18) {
            final sa = ang + (rnd.next() < 0.5 ? 0.6 : -0.6);
            vein.strokeWidth = w * 0.7;
            g.drawLine(
              Offset(x, y),
              Offset(
                x + math.cos(sa) * len * 1.3,
                y + math.sin(sa) * len * 1.3,
              ),
              vein,
            );
          }
        }
      }
    }
    g.restore();

    // bones: tapered and slightly curved, with knuckles
    final inkFill = Paint()..color = _ink;
    void bone(Offset p0, Offset p1, double w0, double w1, double bend) {
      final dx = p1.dx - p0.dx, dy = p1.dy - p0.dy;
      final l = math.sqrt(dx * dx + dy * dy), nx = -dy / l, ny = dx / l;
      final cpx = (p0.dx + p1.dx) / 2 + nx * bend * l,
          cpy = (p0.dy + p1.dy) / 2 + ny * bend * l;
      final path = Path()..moveTo(p0.dx + nx * w0, p0.dy + ny * w0);
      path.quadraticBezierTo(
        cpx + nx * (w0 + w1) / 2,
        cpy + ny * (w0 + w1) / 2,
        p1.dx + nx * w1,
        p1.dy + ny * w1,
      );
      path.lineTo(p1.dx - nx * w1, p1.dy - ny * w1);
      path.quadraticBezierTo(
        cpx - nx * (w0 + w1) / 2,
        cpy - ny * (w0 + w1) / 2,
        p0.dx - nx * w0,
        p0.dy - ny * w0,
      );
      path.close();
      g.drawPath(path, inkFill);
    }

    bone(sh, el, 0.034 * k, 0.024 * k, 0.05);
    bone(el, wr, 0.024 * k, 0.016 * k, -0.04);
    for (var i = 0; i < tips.length; i++) {
      bone(wr, tips[i], 0.012 * k, 0.0025 * k, (i - 2) * 0.03);
    }
    g.drawCircle(el, 0.03 * k, inkFill);
    g.drawCircle(wr, 0.024 * k, inkFill);
    for (final tp in tips) {
      final m = Offset(lerp(wr.dx, tp.dx, 0.45), lerp(wr.dy, tp.dy, 0.45));
      g.drawOval(
        Rect.fromCenter(center: m, width: 0.016 * k, height: 0.012 * k),
        inkFill,
      );
    }
    // thumb: a short finger with a hooked claw, pointing forward
    final th1 = Offset(wr.dx + 0.07 * k, wr.dy - 0.03 * k);
    bone(wr, th1, 0.01 * k, 0.006 * k, 0.1);
    final claw = Path()..moveTo(th1.dx, th1.dy - 0.006 * k);
    claw.quadraticBezierTo(
      th1.dx + 0.045 * k,
      th1.dy - 0.02 * k,
      th1.dx + 0.05 * k,
      th1.dy + 0.025 * k,
    );
    claw.quadraticBezierTo(
      th1.dx + 0.03 * k,
      th1.dy - 0.002 * k,
      th1.dx,
      th1.dy + 0.006 * k,
    );
    g.drawPath(claw, inkFill);
    wing = rec.endRecording().toImageSync(ww, wh);

    // rim: the torn edge catching purple light, on its own layer for additive drawing
    final rrec = PictureRecorder();
    final rg = Canvas(rrec);
    final edgePath = Path()..moveTo(edge[0].dx, edge[0].dy);
    for (var i = 1; i < edge.length; i++) {
      edgePath.lineTo(edge[i].dx, edge[i].dy);
    }
    // faint: light leaking around the thin edge, not an outline
    final rimPaint = Paint()
      ..style = PaintingStyle.stroke
      ..strokeJoin = StrokeJoin.round
      ..color = const Color.fromRGBO(176, 38, 255, 0.06)
      ..strokeWidth = 7;
    rg.drawPath(edgePath, rimPaint);
    rimPaint
      ..color = const Color.fromRGBO(200, 120, 255, 0.22)
      ..strokeWidth = 1;
    rg.drawPath(edgePath, rimPaint);
    rim = rrec.endRecording().toImageSync(ww, wh);

    body = _buildBody(k, rr);
  }

  /// Chest and belly, dorsal spines, a muscled hind leg with talons.
  Image _buildBody(double k, double Function(double, double) rr) {
    final bw = ((ba1 - ba0) * k).ceil(), bh = ((bs1 - bs0) * k).ceil();
    final rec = PictureRecorder();
    final b = Canvas(rec);
    Offset q(double a, double s) => Offset((a - ba0) * k, (s - bs0) * k);
    final ink = Paint()..color = _ink;
    final path = Path();
    final start = q(0.48, -0.48); // neck rising off the top of the screen
    path.moveTo(start.dx, start.dy);
    const belly = [
      [0.3, -0.12],
      [0.16, 0.12],
      [-0.12, 0.16],
      [-0.45, 0.13],
      [-0.8, 0.08],
      [-1.15, 0.02],
    ];
    var prev = start;
    for (final pt in belly) {
      final c = q(pt[0], pt[1]);
      path.quadraticBezierTo(
        prev.dx,
        prev.dy,
        (prev.dx + c.dx) / 2,
        (prev.dy + c.dy) / 2,
      );
      prev = c;
    }
    path.lineTo(prev.dx, prev.dy);
    // back line with spines, from the tail root forward to the neck
    const back = [
      [-1.15, -0.1],
      [-0.85, -0.2],
      [-0.5, -0.3],
      [-0.15, -0.38],
      [0.15, -0.46],
      [0.35, -0.5],
    ];
    for (var i = 0; i < back.length; i++) {
      final c = q(back[i][0], back[i][1]);
      path.lineTo(c.dx, c.dy);
      if (i < back.length - 1) {
        // two curved spines per segment
        final n = q(back[i + 1][0], back[i + 1][1]);
        for (final tt in const [0.33, 0.7]) {
          final sx = lerp(c.dx, n.dx, tt),
              sy = lerp(c.dy, n.dy, tt),
              hgt = rr(0.025, 0.05) * k;
          path.lineTo(sx - 0.012 * k, sy);
          path.quadraticBezierTo(
            sx - 0.004 * k,
            sy - hgt * 0.6,
            sx + 0.016 * k,
            sy - hgt,
          );
          path.lineTo(sx + 0.012 * k, sy);
        }
      }
    }
    path.close();
    b.drawPath(path, ink);

    // hind leg: thigh, shin, foot, three curved talons
    final hip = q(-0.5, 0.1),
        knee = q(-0.44, 0.24),
        ankle = q(-0.58, 0.29),
        foot = q(-0.64, 0.31);
    final leg = Path()..moveTo(hip.dx - 0.07 * k, hip.dy - 0.02 * k);
    leg.quadraticBezierTo(
      hip.dx + 0.07 * k,
      hip.dy - 0.01 * k,
      knee.dx + 0.03 * k,
      knee.dy,
    );
    leg.quadraticBezierTo(
      knee.dx - 0.02 * k,
      knee.dy + 0.04 * k,
      ankle.dx,
      ankle.dy + 0.015 * k,
    );
    leg.lineTo(ankle.dx - 0.005 * k, ankle.dy - 0.018 * k);
    leg.quadraticBezierTo(
      knee.dx - 0.04 * k,
      knee.dy - 0.01 * k,
      hip.dx - 0.07 * k,
      hip.dy + 0.02 * k,
    );
    leg.close();
    b.drawPath(leg, ink);
    final footPath = Path()..moveTo(ankle.dx, ankle.dy - 0.016 * k);
    footPath.lineTo(foot.dx, foot.dy - 0.008 * k);
    footPath.lineTo(foot.dx, foot.dy + 0.01 * k);
    footPath.lineTo(ankle.dx, ankle.dy + 0.016 * k);
    footPath.close();
    b.drawPath(footPath, ink);
    for (var i = 0; i < 3; i++) {
      final tx = foot.dx - i * 0.012 * k, ty = foot.dy + i * 0.006 * k;
      final talon = Path()..moveTo(tx, ty - 0.004 * k);
      talon.quadraticBezierTo(
        tx - 0.035 * k,
        ty - 0.004 * k,
        tx - 0.04 * k,
        ty + 0.03 * k,
      );
      talon.quadraticBezierTo(
        tx - 0.025 * k,
        ty + 0.01 * k,
        tx + 0.002 * k,
        ty + 0.006 * k,
      );
      talon.close();
      b.drawPath(talon, ink);
    }
    return rec.endRecording().toImageSync(bw, bh);
  }

  static const int _tailN = 30;
  final List<double> _tx = List<double>.filled(_tailN + 1, 0);
  final List<double> _ty = List<double>.filled(_tailN + 1, 0);
  final List<double> _th = List<double>.filled(_tailN + 1, 0);

  /// Tail: drawn live so it can whip; tapered, with a row of small spikes and a leaf-shaped spade.
  /// [alpha] is the silhouette opacity (the faint trailing copy uses less than 1).
  void drawTail(Canvas c, double t, double unit, double alpha) {
    final whip = math.sin(t * 4.2) * 0.06,
        whip2 = math.sin(t * 4.2 - 1.1) * 0.04;
    const n = _tailN;
    for (var i = 0; i <= n; i++) {
      final u = i / n, a = -1.12 - u * 0.85;
      final s =
          0.02 -
          u * 0.12 +
          math.sin(u * math.pi) * (whip * 0.9) +
          u * u * whip2 -
          u * u * 0.04;
      _tx[i] = a * unit;
      _ty[i] = s * unit;
      _th[i] = (0.05 * (1 - u) + 0.006) * unit;
    }
    final paint = Paint()..color = _ink.withValues(alpha: alpha);
    final body = Path();
    for (var i = 0; i <= n; i++) {
      if (i == 0) {
        body.moveTo(_tx[i], _ty[i] - _th[i]);
      } else {
        body.lineTo(_tx[i], _ty[i] - _th[i]);
      }
    }
    for (var i = n; i >= 0; i--) {
      body.lineTo(_tx[i], _ty[i] + _th[i] * 0.8);
    }
    body.close();
    c.drawPath(body, paint);
    // spikes on top
    final spikes = Path();
    for (var i = 2; i < 26; i += 3) {
      final h = _th[i] * 1.1;
      spikes.moveTo(_tx[i], _ty[i] - _th[i]);
      spikes.quadraticBezierTo(
        _tx[i] - h * 0.2,
        _ty[i] - _th[i] - h,
        _tx[i] - h * 0.7,
        _ty[i] - _th[i] - h * 1.1,
      );
      spikes.lineTo(_tx[i + 1], _ty[i + 1] - _th[i + 1]);
      spikes.close();
    }
    c.drawPath(spikes, paint);
    final ex = _tx[n], ey = _ty[n];
    final ang = math.atan2(ey - _ty[n - 2], ex - _tx[n - 2]);
    c.save();
    c.translate(ex, ey);
    c.rotate(ang);
    final spade = Path()..moveTo(-0.02 * unit, 0);
    spade.quadraticBezierTo(0.02 * unit, -0.055 * unit, 0.1 * unit, 0);
    spade.quadraticBezierTo(0.02 * unit, 0.05 * unit, -0.02 * unit, 0);
    spade.close();
    c.drawPath(spade, paint);
    c.restore();
  }
}
