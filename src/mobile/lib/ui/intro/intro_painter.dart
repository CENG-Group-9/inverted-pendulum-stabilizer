import 'dart:math' as math;
import 'dart:ui' as ui;

import 'package:flutter/rendering.dart';

import 'intro_dragon.dart';
import 'intro_particles.dart';
import 'intro_scene.dart';
import 'intro_sprites.dart';

/// Paints the intro from [IntroScene] state. Additive blending (the web "lighter") is
/// [BlendMode.plus]; every sprite is a sub-rectangle of one atlas, drawn with one reused paint.
class IntroPainter extends CustomPainter {
  IntroPainter(this.scene) : super(repaint: scene);

  final IntroScene scene;

  final Paint _add = Paint()
    ..blendMode = BlendMode.plus
    ..filterQuality = FilterQuality.low;
  final Paint _over = Paint()..filterQuality = FilterQuality.low;
  final Paint _fill = Paint();

  Size? _shaderSize;
  Paint? _sky;
  final List<Paint> _horizon = [];

  void _ensureShaders(Size s) {
    if (_shaderSize == s) return;
    _shaderSize = s;
    // night sky to a horizon lit by distant fires
    _sky = Paint()
      ..shader = ui.Gradient.linear(
        Offset.zero,
        Offset(0, s.height),
        const [
          Color(0xFF030206),
          Color(0xFF09050F),
          Color(0xFF170A28),
          Color(0xFF260C3A),
        ],
        const [0, 0.55, 0.82, 1],
      );
    // three fires on the horizon: blue left, purple middle, red right
    _horizon.clear();
    for (final (fx, col, a) in [
      (0.12, kBlue, 0.42),
      (0.5, kPurple, 0.5),
      (0.88, kRed, 0.46),
    ]) {
      _horizon.add(
        Paint()
          ..blendMode = BlendMode.plus
          ..shader = ui.Gradient.radial(
            Offset(s.width * fx, s.height * 1.08),
            s.width * 0.5,
            [rgbColor(col, a), rgbColor(col, a * 0.3), rgbColor(col, 0)],
            const [0, 0.55, 1],
          ),
      );
    }
  }

  static int _alpha(double a) {
    final v = (a * 255).round();
    return v < 0 ? 0 : (v > 255 ? 255 : v);
  }

  /// Draws sprite [i] into [dst] with [paint] at opacity [alpha].
  void _sprite(Canvas c, Paint paint, int i, Rect dst, double alpha) {
    if (alpha <= 0.003) return;
    paint.color = Color.fromARGB(_alpha(alpha), 255, 255, 255);
    c.drawImageRect(scene.sprites.atlas, scene.sprites.src(i), dst, paint);
  }

  @override
  void paint(Canvas canvas, Size size) {
    final s = scene;
    if (s.w <= 1 && s.h <= 1) return;
    _ensureShaders(size);
    final w = s.w, h = s.h, t = s.t;
    final full = Rect.fromLTRB(-10, -10, w + 10, h + 10);

    canvas.save();
    canvas.clipRect(Offset.zero & size);
    final dimmed = s.fade < 1;
    if (dimmed) {
      canvas.saveLayer(
        Offset.zero & size,
        Paint()..color = Color.fromRGBO(255, 255, 255, math.max(0.0, s.fade)),
      );
    }

    // ----- scene, shaken by the downbeat and the slam -----
    canvas.save();
    canvas.translate(s.shakeX, s.shakeY);
    canvas.drawRect(full, _sky!);
    final clouds = s.sprites.clouds;
    if (clouds != null) {
      // the smoke drifts left
      final dx = -((t) % 4) * 14 - 10;
      canvas.drawImageRect(
        clouds,
        Rect.fromLTWH(0, 0, clouds.width.toDouble(), clouds.height.toDouble()),
        Rect.fromLTWH(dx, 0, w + 128, h),
        _add,
      );
    }
    for (final p in _horizon) {
      canvas.drawRect(full, p);
    }

    _paintEmbers(canvas, t);
    // the wing (with a faint trailing copy for motion), then the darkness it brings
    _paintDragon(canvas, s.trail, t - 0.03, 0.35);
    _paintDragon(canvas, s.pass, t, 1);
    if (s.gust > 0) {
      _fill.color = Color.fromRGBO(0, 0, 0, s.gust * 0.45);
      canvas.drawRect(full, _fill);
    }
    _paintFire(canvas, t - kFire0, full);
    if (s.slamAt >= 0) _paintSlam(canvas, t - s.slamAt, full);
    if (s.wildAt >= 0) _paintWild(canvas, t - s.wildAt, full);
    canvas.restore();

    // ----- the wordmark sits on top, with a gentler shake -----
    canvas.save();
    canvas.translate(s.shakeX * 0.6, s.shakeY * 0.6);
    s.word.paint(canvas, t, s.slamAt, s.wildAt);
    canvas.restore();

    if (dimmed) canvas.restore();
    canvas.restore();
  }

  void _paintEmbers(Canvas c, double t) {
    final pool = scene.embers;
    for (var i = 0; i < pool.count; i++) {
      final q = pool.items[i];
      final f = q.age / q.life, fl = 0.6 + 0.4 * math.sin(q.ph + t * 9);
      final a = math.min(1.0, f * 6) * (1 - f) * fl;
      _sprite(
        c,
        _add,
        IntroSprites.emberBase + q.c,
        Rect.fromLTWH(q.x - q.r * 3, q.y - q.r * 3, q.r * 6, q.r * 6),
        a,
      );
    }
  }

  void _paintDragon(Canvas c, PassState s, double t, double alpha) {
    if (!s.visible) return;
    final d = scene.dragon, unit = scene.unit;
    final body = d.body, wing = d.wing, rim = d.rim;
    if (body == null || wing == null || rim == null) return;
    final ink = Paint()
      ..filterQuality = FilterQuality.low
      ..color = Color.fromRGBO(255, 255, 255, alpha);
    c.save();
    c.translate(s.x, s.y);
    c.rotate(s.rot);
    // body and tail first, then the wing over them; the wing stretches with the downstroke
    c.drawImageRect(
      body,
      Rect.fromLTWH(0, 0, body.width.toDouble(), body.height.toDouble()),
      Rect.fromLTWH(
        IntroDragon.ba0 * unit,
        IntroDragon.bs0 * unit,
        (IntroDragon.ba1 - IntroDragon.ba0) * unit,
        (IntroDragon.bs1 - IntroDragon.bs0) * unit,
      ),
      ink,
    );
    d.drawTail(c, t, unit, alpha);
    c.save();
    c.scale(1, s.reach);
    final dst = Rect.fromLTWH(
      IntroDragon.wa0 * unit,
      IntroDragon.ws0 * unit,
      (IntroDragon.wa1 - IntroDragon.wa0) * unit,
      (IntroDragon.ws1 - IntroDragon.ws0) * unit,
    );
    final src = Rect.fromLTWH(
      0,
      0,
      wing.width.toDouble(),
      wing.height.toDouble(),
    );
    c.drawImageRect(wing, src, dst, ink);
    if (alpha == 1) c.drawImageRect(rim, src, dst, _add);
    c.restore();
    c.restore();
  }

  /// Fire from off screen: flames push in from the right and their light floods the scene.
  void _paintFire(Canvas c, double ft, Rect full) {
    if (ft <= 0) return;
    final s = scene;
    final i0 = ft < 0.25
        ? smooth(ft / 0.25)
        : math.max(0.0, 1 - (ft - 0.25) / 1.2);
    if (i0 > 0.004) {
      _fill
        ..blendMode = BlendMode.plus
        ..shader = ui.Gradient.radial(
          Offset(s.w * 0.85, s.h * 0.15),
          s.w,
          [
            Color.fromRGBO(255, 70, 110, 0.3 * i0),
            Color.fromRGBO(150, 40, 240, 0.18 * i0),
            const Color(0x00000000),
          ],
          const [0, 0.45, 1],
        );
      c.drawRect(full, _fill);
      _fill
        ..shader = null
        ..blendMode = BlendMode.srcOver;
    }
    final pool = s.flames;
    for (var i = 0; i < pool.count; i++) {
      final q = pool.items[i];
      final f = q.age / q.life, sp = math.sqrt(q.vx * q.vx + q.vy * q.vy);
      // stretch each puff along its motion: streaks while fast, round billows as it slows
      final r = q.r * (0.7 + f * 2.2),
          stretch = 1 + math.min(4.0, sp / (q.r * 12));
      final a = (1 - f) * (f < 0.1 ? f * 10 : 1) * 0.26;
      if (a <= 0.003) continue;
      c.save();
      c.translate(q.x, q.y);
      c.rotate(math.atan2(q.vy, q.vx));
      _sprite(
        c,
        _add,
        IntroSprites.fireBase + math.min(9, (f * 10).floor()),
        Rect.fromLTWH(-r * stretch, -r, r * 2 * stretch, r * 2),
        a,
      );
      c.restore();
    }
  }

  void _paintSlam(Canvas c, double a, Rect full) {
    final s = scene;
    // smoke first, with normal blending, so the glow sits on top of it
    for (var i = 0; i < s.smoke.count; i++) {
      final q = s.smoke.items[i];
      final f = q.age / q.life, r = q.r * (1 + f * q.g);
      _sprite(
        c,
        _over,
        IntroSprites.smoke,
        Rect.fromLTWH(
          q.x - r,
          q.y - r * kFlat * 1.6,
          r * 2,
          r * 2 * kFlat * 1.6,
        ),
        math.sin(math.pi * math.min(1.0, f * 1.3)) * 0.5,
      );
    }
    // soft bloom from the impact point
    final flash = math.max(0.0, 1 - a / 0.35);
    if (flash > 0) {
      _fill
        ..blendMode = BlendMode.plus
        ..shader = ui.Gradient.radial(
          s.wordCenter,
          math.max(s.w, s.h) * 0.7,
          [
            Color.fromRGBO(176, 38, 255, 0.55 * flash),
            Color.fromRGBO(255, 45, 61, 0.16 * flash),
            const Color(0x00000000),
          ],
          const [0, 0.4, 1],
        );
      c.drawRect(full, _fill);
      _fill
        ..shader = null
        ..blendMode = BlendMode.srcOver;
    }
    for (var i = 0; i < s.puffs.count; i++) {
      final q = s.puffs.items[i];
      final f = q.age / q.life, r = q.r * (1 + f * q.g);
      _sprite(
        c,
        _add,
        IntroSprites.puffBase + q.c,
        Rect.fromLTWH(q.x - r, q.y - r * 0.7, r * 2, r * 1.4),
        math.pow(1 - f, 1.6) * 0.42,
      );
    }
    for (var i = 0; i < s.sparks.count; i++) {
      final q = s.sparks.items[i];
      final f = q.age / q.life,
          sp = math.sqrt(q.vx * q.vx + q.vy * q.vy),
          len = 1 + math.min(6.0, sp / 120);
      c.save();
      c.translate(q.x, q.y);
      c.rotate(math.atan2(q.vy, q.vx));
      _sprite(
        c,
        _add,
        IntroSprites.emberBase + q.c,
        Rect.fromLTWH(-q.r * 3 * len, -q.r * 3, q.r * 6 * len, q.r * 6),
        1 - f,
      );
      c.restore();
    }
  }

  /// Wildfire: green light washes over the scene around the word, flames rise from the letters.
  void _paintWild(Canvas c, double a, Rect full) {
    final s = scene;
    final i0 = smooth(math.min(1.0, a / 0.6)); // ignites over ~0.6 s
    final box = s.word.box;
    final fl = 0.85 + 0.15 * math.sin(a * 23) * math.sin(a * 7.3);
    _fill
      ..blendMode = BlendMode.plus
      ..shader = ui.Gradient.radial(
        box.center,
        box.width * 0.9,
        [
          Color.fromRGBO(40, 255, 110, 0.22 * i0 * fl),
          Color.fromRGBO(0, 190, 90, 0.09 * i0 * fl),
          const Color(0x00000000),
        ],
        const [0, 0.5, 1],
      );
    c.drawRect(full, _fill);
    _fill
      ..shader = null
      ..blendMode = BlendMode.srcOver;
    for (var i = 0; i < s.wildFlames.count; i++) {
      final q = s.wildFlames.items[i];
      final f = q.age / q.life,
          r = q.r * (1 + f * 1.8),
          st = 1.6 + f; // tall, flame-shaped
      final al = (f < 0.15 ? f / 0.15 : 1) * (1 - f) * 0.55;
      _sprite(
        c,
        _add,
        IntroSprites.wildBase + math.min(9, (f * 10).floor()),
        Rect.fromLTWH(q.x - r, q.y - r * st, r * 2, r * 2 * st),
        al,
      );
    }
  }

  @override
  bool shouldRepaint(IntroPainter oldDelegate) => oldDelegate.scene != scene;
}
