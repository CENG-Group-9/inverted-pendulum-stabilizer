import 'dart:math' as math;
import 'dart:typed_data';
import 'dart:ui' hide Gradient;
import 'dart:ui' as ui;

import 'package:flutter/animation.dart';
import 'package:flutter/painting.dart';

import 'intro_particles.dart';

/// Filled pixels of the wordmark (positions relative to the wordmark box), used as flame emitters.
class GlyphSamples {
  GlyphSamples(this.all, this.allCount, this.top, this.topCount);

  /// x, y pairs.
  final Float32List all;
  final int allCount;

  /// Pixels whose upper neighbor is empty: the letters' top edges.
  final Float32List top;
  final int topCount;
}

/// The "BALERION" wordmark painted by hand. On the web it is DOM text animated by CSS; here each
/// CSS state (ghost outline, red/blue split copies, slam + pulse, wildfire + flicker, the small
/// subtitle) is reproduced with layers of one white text painter that are tinted, blurred and
/// gradient-filled on the fly.
class IntroWordmark {
  /// One place to swap the wordmark font later (null: the default font).
  static const String? fontFamily = null;
  static const FontWeight fontWeight = FontWeight.w900;
  static const String text = 'BALERION';
  static const String subtitle = 'GTU · CSE396 · GROUP 9';

  static const double _splitDur = 0.42;
  static const double _slamDur = 0.55;

  static final Cubic _splitCurve = Cubic(0.2, 0.8, 0.3, 1);
  static final Cubic _slamCurve = Cubic(0.2, 1.5, 0.35, 1);
  static final Cubic _wildCurve = Cubic(0.3, 0.6, 0.3, 1);

  TextPainter? _white;
  TextPainter? _ghost;
  TextPainter? _sub;
  Offset _textOff = Offset.zero;
  Offset _subOff = Offset.zero;
  double _screenW = 400;
  Rect _subRect = Rect.zero;
  ui.Shader? _fireShader;
  ui.Shader? _wildShader;
  ui.Shader? _subShader;
  final Float64List _skew = Float64List.fromList([
    1,
    0,
    0,
    0,
    0,
    1,
    0,
    0,
    0,
    0,
    1,
    0,
    0,
    0,
    0,
    1,
  ]);

  /// The wordmark box (the web "stack": text plus padding) in screen coordinates.
  Rect box = Rect.zero;
  double fontSize = 48;
  GlyphSamples? glyph;
  int _sampleToken = 0;

  Offset get center => box.center;

  void layout(Size size) {
    _screenW = size.width;
    var fs = (size.width * 0.12).clamp(48.0, 160.0);
    TextPainter make(double f, {Paint? foreground}) => TextPainter(
      text: TextSpan(
        text: text,
        style: TextStyle(
          fontFamily: fontFamily,
          fontSize: f,
          fontWeight: fontWeight,
          letterSpacing: f * 0.08,
          height: 1,
          color: foreground == null ? const Color(0xFFFFFFFF) : null,
          foreground: foreground,
        ),
      ),
      textDirection: TextDirection.ltr,
    )..layout();
    var white = make(fs);
    final maxW = size.width * 0.94;
    if (white.width + fs * 0.3 > maxW) {
      fs *= maxW / (white.width + fs * 0.3); // never wider than the screen
      white = make(fs);
    }
    fontSize = fs;
    final padX = fs * 0.15, padY = fs * 0.1;
    final boxW = white.width + padX * 2, boxH = white.height + padY * 2;
    final sub = TextPainter(
      text: TextSpan(
        text: subtitle,
        style: const TextStyle(
          fontFamily: 'monospace',
          fontSize: 13,
          fontWeight: FontWeight.w600,
          letterSpacing: 13 * 0.3,
          color: Color(0xFFFFFFFF),
        ),
      ),
      textDirection: TextDirection.ltr,
    )..layout();
    // the web block (stack + subtitle) is centered at 60% of the height
    final blockH = boxH + 14 + sub.height;
    final top = size.height * 0.6 - blockH / 2;
    box = Rect.fromLTWH((size.width - boxW) / 2, top, boxW, boxH);
    _textOff = box.topLeft + Offset(padX, padY);
    _white = white;
    _ghost = make(
      fs,
      foreground: Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = 1
        ..color = const Color.fromRGBO(176, 38, 255, 0.28),
    );
    _sub?.dispose();
    _sub = sub;
    _subOff = Offset((size.width - sub.width) / 2, box.bottom + 14);
    _subRect = _subOff & sub.size;

    // 100deg gradient (red 12%, purple 50%, blue 88%) across the box, like the CSS
    final ang = 100 * math.pi / 180;
    final dir = Offset(math.sin(ang), -math.cos(ang));
    final len = (boxW * math.sin(ang)).abs() + (boxH * math.cos(ang)).abs();
    _fireShader = ui.Gradient.linear(
      box.center - dir * (len / 2),
      box.center + dir * (len / 2),
      [rgbColor(kRed), rgbColor(kPurple), rgbColor(kBlue)],
      const [0.12, 0.5, 0.88],
    );
    // wildfire: dark green at the bottom, lime at the top
    _wildShader = ui.Gradient.linear(
      box.bottomCenter,
      box.topCenter,
      const [
        Color(0xFF00A843),
        Color(0xFF1FE26A),
        Color(0xFF5DFF7F),
        Color(0xFFB8FF3A),
      ],
      const [0, 0.38, 0.7, 1],
    );
    _subShader = ui.Gradient.linear(
      _subRect.centerLeft,
      _subRect.centerRight,
      [rgbColor(kRed), rgbColor(kPurple), rgbColor(kBlue)],
      const [0, 0.5, 1],
    );
  }

  /// Renders the wordmark once at 1/3 resolution and keeps the filled pixels as flame emitters.
  /// Asynchronous (the pixel readback) and started at layout time, long before the wildfire phase,
  /// so the animation never hitches on it.
  Future<void> sampleGlyphs() async {
    final token = ++_sampleToken;
    final white = _white;
    if (white == null) return;
    glyph = null;
    const s = 3;
    final w = (box.width / s).ceil(), h = (box.height / s).ceil();
    if (w <= 0 || h <= 0) return;
    final rec = PictureRecorder();
    final c = Canvas(rec)..scale(1 / s);
    white.paint(c, _textOff - box.topLeft);
    final img = await rec.endRecording().toImage(w, h);
    final data = await img.toByteData();
    img.dispose();
    if (data == null || token != _sampleToken) return;
    final all = Float32List(w * h * 2), top = Float32List(w * h * 2);
    var na = 0, nt = 0;
    bool on(int x, int y) => y >= 0 && data.getUint8((y * w + x) * 4 + 3) > 120;
    for (var y = 0; y < h; y++) {
      for (var x = 0; x < w; x++) {
        if (!on(x, y)) continue;
        all[na * 2] = x * s.toDouble();
        all[na * 2 + 1] = y * s.toDouble();
        na++;
        if (!on(x, y - 2)) {
          top[nt * 2] = x * s.toDouble();
          top[nt * 2 + 1] = y * s.toDouble();
          nt++;
        }
      }
    }
    if (na > 0) glyph = GlyphSamples(all, na, top, nt);
  }

  void dispose() {
    _sampleToken++;
    _sub?.dispose();
    _sub = null;
  }

  // ---------- layer helpers ----------

  /// The white text tinted with [color] and blurred by [sigma]: a CSS text-shadow / drop-shadow.
  void _tinted(
    Canvas c,
    Color color,
    double sigma, {
    BlendMode mode = BlendMode.srcOver,
  }) {
    final p = Paint()
      ..blendMode = mode
      ..colorFilter = ColorFilter.mode(color, BlendMode.srcIn);
    if (sigma > 0.4) {
      p.imageFilter = ImageFilter.blur(
        sigmaX: sigma,
        sigmaY: sigma,
        tileMode: TileMode.decal,
      );
    }
    c.saveLayer(box.inflate(sigma * 3 + 2), p);
    _white!.paint(c, _textOff);
    c.restore();
  }

  /// The text filled with a gradient (CSS background-clip: text).
  void _gradientText(
    Canvas c,
    Shader shader, {
    double opacity = 1,
    double blur = 0,
    double brightness = 1,
  }) {
    final p = Paint()..color = Color.fromRGBO(255, 255, 255, opacity);
    if (blur > 0.4) {
      p.imageFilter = ImageFilter.blur(
        sigmaX: blur,
        sigmaY: blur,
        tileMode: TileMode.decal,
      );
    }
    if (brightness != 1) {
      final b = brightness;
      p.colorFilter = ColorFilter.matrix([
        b,
        0,
        0,
        0,
        0,
        0,
        b,
        0,
        0,
        0,
        0,
        0,
        b,
        0,
        0,
        0,
        0,
        0,
        1,
        0,
      ]);
    }
    final bounds = box.inflate(blur * 3 + 2);
    c.saveLayer(bounds, p);
    _white!.paint(c, _textOff);
    c.drawRect(
      bounds,
      Paint()
        ..shader = shader
        ..blendMode = BlendMode.srcIn,
    );
    c.restore();
  }

  /// Draws every wordmark layer for time [t]. [slamAt] and [wildAt] are the times those phases began
  /// (negative: not yet).
  void paint(Canvas c, double t, double slamAt, double wildAt) {
    if (_white == null) return;
    _ghost!.paint(c, _textOff);
    if (t > kIgnite) {
      _paintSplits(c, t - kIgnite, slamAt >= 0 ? t - slamAt : -1);
    }
    if (slamAt >= 0) {
      _paintFire(
        c,
        t - slamAt,
        wildAt >= 0 ? t - wildAt : -1,
        wildAt >= 0 ? wildAt - slamAt : 0,
      );
    }
    if (wildAt >= 0) _paintWild(c, t - wildAt);
    if (slamAt >= 0) _paintSubtitle(c, t - slamAt);
  }

  // 1) on "lit": a red copy and a blue copy slide in from both sides (RGB split) and meet.
  void _paintSplits(Canvas c, double a, double st) {
    final p = _splitCurve.transform(clamp01(a / _splitDur));
    var fade = 1.0;
    if (st >= 0) fade = 1 - Curves.ease.transform(clamp01(st / 0.45));
    final op = 0.9 * p * fade;
    if (op < 0.004) return;
    final cx = box.center.dx, cy = box.center.dy;
    for (final red in const [true, false]) {
      final dx = red
          ? lerp(-0.14 * _screenW, -3, p)
          : lerp(0.14 * _screenW, 3, p);
      final skew = (red ? -12 : 12) * (1 - p) * math.pi / 180;
      c.save();
      c.translate(dx, 0);
      c.translate(cx, cy);
      _skew[4] = math.tan(skew);
      c.transform(_skew);
      c.translate(-cx, -cy);
      final col = red ? kRed : kBlue;
      _tinted(c, rgbColor(col, 0.8 * op), 12, mode: BlendMode.screen);
      _tinted(c, rgbColor(col, op), 0, mode: BlendMode.screen);
      c.restore();
    }
  }

  // 2) the red > purple > blue wordmark slams in with a glow, then pulses.
  void _paintFire(Canvas c, double st, double wa, double wildDelay) {
    final center = box.center;
    c.save();
    double opacity, blur;
    // glow layers: purple (radius, alpha), red or blue (radius, alpha), green (radius, alpha)
    double r1, a1, r2, a2;
    Color col2;
    if (st < _slamDur) {
      final p = _slamCurve.transform(st / _slamDur);
      opacity = clamp01(p);
      final scale = lerp(1.35, 1, p);
      blur = math.max(0.0, lerp(12, 0, p));
      r1 = math.max(0.0, 22 * p);
      a1 = clamp01(0.75 * p);
      r2 = math.max(0.0, 48 * p);
      a2 = clamp01(0.35 * p);
      col2 = rgbColor(kRed, a2);
      c.translate(center.dx, center.dy);
      c.scale(scale);
      c.translate(-center.dx, -center.dy);
    } else {
      // pulse: alternates between two glows, ease-in-out, 2.4 s
      final pulse = _pulse(wa >= 0 ? wildDelay : st);
      opacity = 1;
      blur = 0;
      r1 = lerp(22, 30, pulse);
      a1 = lerp(0.75, 0.9, pulse);
      r2 = lerp(48, 60, pulse);
      a2 = lerp(0.35, 0.45, pulse);
      col2 = rgbColor(mixRgb(kRed, kBlue, pulse), a2);
    }
    var green = 0.0;
    if (wa >= 0) {
      // the wildfire class swaps the glow for a soft green one (CSS transition .6 s)
      green = Curves.ease.transform(clamp01(wa / 0.6));
      a1 *= 1 - green;
      a2 *= 1 - green;
      col2 = rgbColor(mixRgb(kRed, kBlue, 0), a2);
    }
    if (a1 > 0.004) _tinted(c, rgbColor(kPurple, a1 * opacity), r1 / 2);
    if (a2 > 0.004) _tinted(c, col2, r2 / 2);
    if (green > 0.004) {
      _tinted(c, rgbColor(const [0, 220, 100], 0.5 * green), 9);
    }
    _gradientText(c, _fireShader!, opacity: opacity, blur: blur);
    c.restore();
  }

  /// Pulse phase 0..1 at slam-relative time [st] (the pulse starts .55 s after the slam).
  double _pulse(double st) {
    final tt = math.max(0.0, st - _slamDur);
    final ph = (tt / 2.4) % 2;
    return Curves.easeInOut.transform(ph < 1 ? ph : 2 - ph);
  }

  // 3) wildfire: the letters catch fire by fading in through a blur, then flicker while they burn.
  void _paintWild(Canvas c, double a) {
    double r1, a1, r2, a2, bright, op, blur;
    List<double> c1, c2;
    if (a < 0.9) {
      final p = _wildCurve.transform(clamp01(a / 0.9));
      op = p;
      blur = lerp(6, 0, p);
      bright = lerp(1.4, 1, p);
      r1 = 14 * p;
      a1 = 0.85 * p;
      r2 = 40 * p;
      a2 = 0.55 * p;
      c1 = const [57, 255, 106];
      c2 = const [0, 200, 90];
    } else {
      op = 1;
      blur = 0;
      final ph = ((a - 0.9) / 0.9) % 2;
      final p = ph < 1 ? ph : 2 - ph;
      const k0 = _Flick(14, 0.85, [57, 255, 106], 40, 0.55, [0, 200, 90], 1);
      const k1 = _Flick(20, 0.95, [90, 255, 120], 56, 0.6, [0, 220, 100], 1.12);
      const k2 = _Flick(11, 0.75, [57, 255, 106], 34, 0.5, [0, 180, 80], 0.95);
      final _Flick f0, f1;
      double e;
      if (p < 0.45) {
        f0 = k0;
        f1 = k1;
        e = Curves.easeInOut.transform(p / 0.45);
      } else {
        f0 = k1;
        f1 = k2;
        e = Curves.easeInOut.transform((p - 0.45) / 0.55);
      }
      r1 = lerp(f0.r1, f1.r1, e);
      a1 = lerp(f0.a1, f1.a1, e);
      r2 = lerp(f0.r2, f1.r2, e);
      a2 = lerp(f0.a2, f1.a2, e);
      c1 = mixRgb(f0.c1, f1.c1, e);
      c2 = mixRgb(f0.c2, f1.c2, e);
      bright = lerp(f0.bright, f1.bright, e);
    }
    if (op < 0.004) return;
    if (a1 > 0.004) _tinted(c, rgbColor(c1, a1 * op), r1 / 2);
    if (a2 > 0.004) _tinted(c, rgbColor(c2, a2 * op), r2 / 2);
    _gradientText(c, _wildShader!, opacity: op, blur: blur, brightness: bright);
  }

  void _paintSubtitle(Canvas c, double st) {
    final op = 0.9 * Curves.ease.transform(clamp01((st - 0.35) / 0.6));
    if (op < 0.004) return;
    final bounds = _subRect.inflate(2);
    c.saveLayer(bounds, Paint()..color = Color.fromRGBO(255, 255, 255, op));
    _sub!.paint(c, _subOff);
    c.drawRect(
      bounds,
      Paint()
        ..shader = _subShader
        ..blendMode = BlendMode.srcIn,
    );
    c.restore();
  }
}

/// One keyframe of the wildfire flicker.
class _Flick {
  const _Flick(
    this.r1,
    this.a1,
    this.c1,
    this.r2,
    this.a2,
    this.c2,
    this.bright,
  );
  final double r1, a1, r2, a2, bright;
  final List<double> c1, c2;
}
