import 'dart:math' as math;
import 'dart:ui';

import 'intro_particles.dart';

/// Soft radial sprites packed into one atlas, plus the smoke-cloud sky texture.
/// Everything is painted once; the per-frame code only draws sub-rectangles of the atlas.
class IntroSprites {
  IntroSprites() {
    _buildAtlas();
  }

  static const int cell = 64;
  static const int _cols = 8;

  // Atlas layout (cell indices).
  static const int fireBase = 0; // 10 steps, hot -> cool
  static const int emberBase = 10; // red, purple, blue
  static const int wildBase = 13; // 10 steps, lime -> smoke
  static const int smoke = 23;
  static const int puffBase = 24; // 16 steps along the blue-purple-red gradient
  static const int puffCount = 16;
  static const int _total = 40;

  late final Image atlas;
  final List<Rect> _rects = List<Rect>.generate(
    _total,
    (i) => Rect.fromLTWH(
      (i % _cols) * cell.toDouble(),
      (i ~/ _cols) * cell.toDouble(),
      cell.toDouble(),
      cell.toDouble(),
    ),
    growable: false,
  );

  /// Smoke clouds lit from below; null until [buildClouds].
  Image? clouds;

  Rect src(int i) => _rects[i];

  void _buildAtlas() {
    final rec = PictureRecorder();
    final c = Canvas(rec);
    void sprite(int i, List<double> rgb, double core) {
      final r = _rects[i];
      final p = Paint()
        ..shader = Gradient.radial(
          r.center,
          cell / 2,
          [rgbColor(rgb), rgbColor(rgb, 0.5), rgbColor(rgb, 0)],
          [0, core, 1],
        );
      c.drawRect(r, p);
    }

    for (var i = 0; i < 10; i++) {
      sprite(fireBase + i, fireRgb(i / 9), 0.3);
      sprite(wildBase + i, greenRgb(i / 9), 0.25);
    }
    for (var i = 0; i < 3; i++) {
      sprite(emberBase + i, const [kRed, kPurple, kBlue][i], 0.15);
    }
    sprite(smoke, const [34, 14, 52], 0.45);
    for (var i = 0; i < puffCount; i++) {
      sprite(puffBase + i, triRgb(i / (puffCount - 1)), 0.38);
    }
    atlas = rec.endRecording().toImageSync(
      _cols * cell,
      ((_total + _cols - 1) ~/ _cols) * cell,
    );
  }

  /// Smoke clouds lit from below by fires on the ground, painted once and drifted slowly.
  /// They give the black wing something to cut out of.
  void buildClouds(double w, double h) {
    clouds?.dispose();
    final cw = (w * 0.5).round() + 64, ch = (h * 0.5).round();
    final rec = PictureRecorder();
    final g = Canvas(rec);
    final rnd = Lcg(7);
    for (var i = 0; i < 260; i++) {
      final y =
          math.pow(rnd.next(), 0.7).toDouble() *
          ch; // denser and brighter toward the horizon
      final x = rnd.next() * cw, rad = (0.06 + rnd.next() * 0.16) * cw;
      final hot = math.pow(y / ch, 1.6).toDouble();
      // lit blue on the left, purple in the middle, red on the right
      final col = triRgb(x / cw);
      final k = lerp(0.12, 0.62, hot);
      final rr = (col[0] * k).toInt(),
          gg = (col[1] * k).toInt(),
          bb = (col[2] * k).toInt();
      _blob(
        g,
        x,
        y,
        rad,
        Color.fromRGBO(rr, gg, bb, 0.04 + 0.085 * hot),
        Color.fromRGBO(rr, gg, bb, 0),
      );
    }
    // darker cloud bands on top, so the light breaks through in patches
    for (var i = 0; i < 70; i++) {
      final x = rnd.next() * cw,
          y = rnd.next() * ch * 0.85,
          rad = (0.05 + rnd.next() * 0.12) * cw;
      _blob(
        g,
        x,
        y,
        rad,
        const Color.fromRGBO(5, 3, 9, 0.35),
        const Color.fromRGBO(5, 3, 9, 0),
      );
    }
    clouds = rec.endRecording().toImageSync(cw, ch);
  }

  static void _blob(
    Canvas g,
    double x,
    double y,
    double rad,
    Color inner,
    Color outer,
  ) {
    final p = Paint()
      ..shader = Gradient.radial(Offset(x, y), rad, [inner, outer]);
    g.drawRect(Rect.fromLTRB(x - rad, y - rad, x + rad, y + rad), p);
  }

  void dispose() {
    atlas.dispose();
    clouds?.dispose();
    clouds = null;
  }
}
