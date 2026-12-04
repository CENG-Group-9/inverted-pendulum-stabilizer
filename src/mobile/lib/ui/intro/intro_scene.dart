import 'dart:async';
import 'dart:math' as math;
import 'dart:ui';

import 'package:flutter/foundation.dart';

import 'intro_dragon.dart';
import 'intro_particles.dart';
import 'intro_sprites.dart';
import 'intro_wordmark.dart';

/// The blast spreads along the ground, seen from slightly above.
const double kFlat = 0.42;

/// Scales the blast and wildfire particle counts (fill rate is the cost on a phone).
const double kBlastQuality = 0.75;

/// The intro simulation: owns the particle pools and the one-time art, advances them with [step]
/// and notifies listeners once per frame. The painter only reads this state.
class IntroScene extends ChangeNotifier {
  IntroScene() {
    for (var i = 0; i < 5; i++) {
      _lobes[i] = (f: i + 2.0, p: rnd(0, 6.28), a: rnd(0.08, 0.22) / (i + 1));
    }
  }

  final math.Random _rng = math.Random();
  double rnd(double a, double b) => a + _rng.nextDouble() * (b - a);
  double rnd01() => _rng.nextDouble();

  final IntroSprites sprites = IntroSprites();
  final IntroDragon dragon = IntroDragon();
  final IntroWordmark word = IntroWordmark();

  // Pools: one per kind, so each kind is drawn in its own layer.
  final ParticlePool embers = ParticlePool(170);
  final ParticlePool flames = ParticlePool(340);
  final ParticlePool smoke = ParticlePool(120);
  final ParticlePool puffs = ParticlePool(340);
  final ParticlePool sparks = ParticlePool(300);
  final ParticlePool wildFlames = ParticlePool(700);

  final PassState pass = PassState();
  final PassState trail = PassState();

  Size size = Size.zero;
  double w = 1;
  double h = 1;

  /// Wing span unit: bigger than the screen.
  double unit = 1;

  double t = 0;
  double dt = 0;
  double _last = -1;

  /// Air pushed by the passing wing, 0..1.
  double gust = 0;
  double shakeX = 0;
  double shakeY = 0;
  double slamAt = -1;
  double wildAt = -1;
  Offset wordCenter = Offset.zero;

  /// 1 while the intro is fully visible, fading to 0 when it ends.
  double fade = 1;

  final List<({double f, double p, double a})> _lobes = List.filled(5, (
    f: 2.0,
    p: 0.0,
    a: 0.0,
  ));
  bool _seeded = false;

  // ---------- layout ----------

  /// Rebuilds everything that depends on the screen size. Cheap no-op when the size is unchanged.
  void configure(Size s) {
    final nw = math.max(1.0, s.width), nh = math.max(1.0, s.height);
    if (s == size && dragon.ready) return;
    size = s;
    w = nw;
    h = nh;
    unit = math.max(w, h) * 0.95;
    sprites.buildClouds(w, h);
    dragon.build(unit);
    word.layout(Size(w, h));
    unawaited(word.sampleGlyphs());
    if (!_seeded) {
      _seeded = true;
      for (var i = 0; i < 70; i++) {
        _addEmber(rnd01() * w, rnd(0.35, 1.05) * h, rnd01() < 0.6);
      }
    }
  }

  // ---------- spawning ----------

  void _addEmber(double x, double y, bool far) {
    final q = embers.spawn();
    if (q == null) return;
    q
      ..x = x
      ..y = y
      ..vx = rnd(-10, 10)
      ..vy = rnd(-55, -20) * (far ? 0.6 : 1)
      ..life = rnd(2.5, 5)
      ..r = far ? rnd(1, 2) : rnd(2, 4.5)
      ..ph = rnd(0, 6.28)
      ..c = _rng.nextInt(3);
  }

  /// The breath: a stream from a mouth just beyond the top-right corner, sweeping down toward the word.
  void _addFlame(double ft) {
    final q = flames.spawn();
    if (q == null) return;
    final sx = w * 1.06, sy = -h * 0.04;
    final tx = w * lerp(0.85, 0.45, clamp01(ft / 0.6)), ty = h * 0.62;
    final base = math.atan2(ty - sy, tx - sx);
    final a = base + rnd(-0.12, 0.12),
        sp = math.sqrt(w * w + h * h) * rnd(1.5, 2.0);
    q
      ..x = sx
      ..y = sy
      ..vx = math.cos(a) * sp
      ..vy = math.sin(a) * sp
      ..life = rnd(0.6, 0.95)
      ..r = rnd(0.014, 0.026) * math.max(w, h);
  }

  double _front(double th) {
    var s = 1.0;
    for (final l in _lobes) {
      s += l.a * math.sin(l.f * th + l.p);
    }
    return s;
  }

  int _puffSprite() => (rnd01() * (IntroSprites.puffCount - 1)).round();

  /// The slam: sparks fly out in all three colors, and an organic blast rolls out along the ground.
  /// Hundreds of soft energy and smoke puffs are thrown out; each direction gets its own speed from a
  /// smooth random function around the circle, so the front is ragged and billowing; heavy drag makes
  /// the cloud roll out and stall the way a real blast front does.
  void _slam() {
    final cx = wordCenter.dx, cy = wordCenter.dy;
    final s = math.max(w, h);
    for (var i = 0; i < 150; i++) {
      final q = sparks.spawn();
      if (q == null) break;
      final a = rnd(0, math.pi * 2), sp = rnd(250, 1100);
      q
        ..x = cx + math.cos(a) * rnd(0, w * 0.18)
        ..y = cy + math.sin(a) * rnd(0, 40)
        ..vx = math.cos(a) * sp
        ..vy = math.sin(a) * sp * 0.6
        ..life = rnd(0.5, 1.3)
        ..r = rnd(1.5, 3.5)
        ..c = _rng.nextInt(3);
    }
    final nPuff = (320 * kBlastQuality).round();
    for (var i = 0; i < nPuff; i++) {
      final q = puffs.spawn();
      if (q == null) break;
      final th = rnd(0, math.pi * 2);
      final v =
          s *
          rnd(0.75, 1.25) *
          _front(th) *
          (rnd01() < 0.25 ? rnd(0.35, 0.7) : 1);
      q
        ..x = cx + rnd(-20, 20)
        ..y = cy + rnd(-8, 8)
        ..vx = math.cos(th) * v
        ..vy = math.sin(th) * v * kFlat
        ..life = rnd(0.7, 1.5)
        ..r = s * rnd(0.012, 0.03)
        ..g = rnd(1.6, 3.2)
        ..c = _puffSprite()
        ..sp = rnd(-2, 2);
    }
    final nSmoke = (110 * kBlastQuality).round();
    for (var i = 0; i < nSmoke; i++) {
      final q = smoke.spawn();
      if (q == null) break;
      final th = rnd(0, math.pi * 2);
      final v = s * rnd(0.45, 0.85) * _front(th);
      q
        ..x = cx
        ..y = cy
        ..vx = math.cos(th) * v
        ..vy = math.sin(th) * v * kFlat
        ..life = rnd(1.2, 2.1)
        ..r = s * rnd(0.03, 0.06)
        ..g = rnd(1.4, 2.2);
    }
    for (var i = 0; i < 120; i++) {
      final q = sparks.spawn();
      if (q == null) break;
      final th = rnd(0, math.pi * 2);
      final v = s * rnd(0.9, 1.5) * _front(th);
      q
        ..x = cx
        ..y = cy
        ..vx = math.cos(th) * v
        ..vy = math.sin(th) * v * kFlat
        ..life = rnd(0.6, 1.2)
        ..r = rnd(1.2, 2.8)
        ..c = _rng.nextInt(3)
        ..ring = true;
    }
  }

  // ---------- simulation ----------

  /// Advances to time [now] (seconds since the intro started) and asks for a repaint.
  void step(double now) {
    if (_last < 0) _last = now;
    dt = math.min(now - _last, 0.05);
    _last = now;
    t = now;
    _simulate();
    notifyListeners();
  }

  /// Fade-out progress only: the scene is frozen, the whole picture just dims.
  void setFade(double v) {
    fade = v;
    notifyListeners();
  }

  void _simulate() {
    pass.update(t, w, unit);
    trail.update(t - 0.03, w, unit);
    // gust: the passing wing pushes air along its path, strongest right as it goes over
    gust = pass.visible ? math.sin(math.pi * pass.u) : 0;
    // a heavy downbeat shakes the frame for a moment, and so does the slam
    final st = slamAt < 0 ? 99.0 : t - slamAt;
    final shake =
        math.max(0.0, 1 - (pass.u - 0.5).abs() / 0.12) * 5 +
        math.max(0.0, 1 - st / 0.4) * 10;
    shakeX = (rnd01() - 0.5) * shake;
    shakeY = (rnd01() - 0.5) * shake;

    _updateEmbers();
    if (rnd01() < dt * 22) _addEmber(rnd(0, w), h + 10, rnd01() < 0.5);

    final ft = t - kFire0;
    if (ft > 0) {
      if (ft < 0.6) {
        final n = (dt * 420).ceil();
        for (var k = 0; k < n; k++) {
          _addFlame(ft);
        }
      }
      _updateFlames();
    }
    if (slamAt < 0 && t > kSlam) {
      slamAt = t;
      wordCenter = word.center;
      _slam();
    }
    if (slamAt >= 0) _updateSlam();
    if (wildAt < 0 && t > kWild) wildAt = t;
    if (wildAt >= 0) _updateWild(t - wildAt);
  }

  void _updateEmbers() {
    final drag = math.pow(0.5, dt).toDouble();
    for (var i = embers.count - 1; i >= 0; i--) {
      final q = embers.items[i];
      q.age += dt;
      if (q.age > q.life || q.y < -20 || q.x > w + 40) {
        embers.removeAt(i);
        continue;
      }
      q.vx += gust * 900 * dt * (0.4 + q.r / 4);
      q.vx *= drag;
      q.vy -= gust * 120 * dt;
      q.x += q.vx * dt;
      q.y += q.vy * dt;
    }
  }

  void _updateFlames() {
    final drag = math.pow(0.25, dt).toDouble();
    for (var i = flames.count - 1; i >= 0; i--) {
      final q = flames.items[i];
      q.age += dt;
      if (q.age > q.life) {
        flames.removeAt(i);
        continue;
      }
      q.vx *= drag;
      q.vy = q.vy * drag - 120 * dt;
      q.x += q.vx * dt;
      q.y += q.vy * dt;
    }
  }

  void _updateSlam() {
    final pdrag = math.pow(0.03, dt).toDouble(),
        sdrag = math.pow(0.12, dt).toDouble();
    for (var i = smoke.count - 1; i >= 0; i--) {
      final q = smoke.items[i];
      q.age += dt;
      if (q.age > q.life) {
        smoke.removeAt(i);
        continue;
      }
      q.vx *= sdrag;
      q.vy = q.vy * sdrag - 18 * dt;
      q.x += q.vx * dt;
      q.y += q.vy * dt;
    }
    // the energy puffs: decelerate, swell, swirl a little and fade
    for (var i = puffs.count - 1; i >= 0; i--) {
      final q = puffs.items[i];
      q.age += dt;
      if (q.age > q.life) {
        puffs.removeAt(i);
        continue;
      }
      q.vx *= pdrag;
      q.vy *= pdrag;
      final sw = q.sp * 40 * dt; // a little curl
      q.vx += -q.vy * sw * 0.02;
      q.vy += q.vx * sw * 0.02 * kFlat;
      q.x += q.vx * dt;
      q.y += q.vy * dt - 14 * dt;
    }
    final drag = math.pow(0.08, dt).toDouble(),
        ringDrag = math.pow(0.35, dt).toDouble();
    for (var i = sparks.count - 1; i >= 0; i--) {
      final q = sparks.items[i];
      q.age += dt;
      if (q.age > q.life) {
        sparks.removeAt(i);
        continue;
      }
      if (q.ring) {
        q.vx *= ringDrag;
        q.vy *= ringDrag;
      } else {
        q.vx *= drag;
        q.vy = q.vy * drag + 220 * dt;
      }
      q.x += q.vx * dt;
      q.y += q.vy * dt;
    }
  }

  /// Green flames rise from the letters themselves: mostly from the top edges, some from inside,
  /// climbing as the fire spreads.
  void _updateWild(double a) {
    final g = word.glyph;
    if (g != null) {
      final i0 = smooth(math.min(1.0, a / 0.6));
      final bx = word.box.left, by = word.box.top, bh = word.box.height;
      final minY =
          word.box.center.dy +
          bh * 0.5 -
          bh * math.min(1.0, a / 0.6) * 1.1; // spreads bottom-up
      final n = (900 * kBlastQuality * i0 * dt).ceil();
      for (var k = 0; k < n; k++) {
        final useTop = rnd01() < 0.72 && g.topCount > 0;
        final cnt = useTop ? g.topCount : g.allCount;
        final arr = useTop ? g.top : g.all;
        final idx = _rng.nextInt(cnt) * 2;
        final py = by + arr[idx + 1];
        if (py < minY) continue;
        final q = wildFlames.spawn();
        if (q == null) break;
        q
          ..x = bx + arr[idx] + rnd(-2, 2)
          ..y = py
          ..vx = rnd(-14, 14)
          ..vy = rnd(-120, -40)
          ..life = rnd(0.35, 0.85)
          ..r = rnd(3, 7)
          ..ph = rnd(0, 6.28);
      }
    }
    for (var i = wildFlames.count - 1; i >= 0; i--) {
      final q = wildFlames.items[i];
      q.age += dt;
      if (q.age > q.life) {
        wildFlames.removeAt(i);
        continue;
      }
      q.vy -= 260 * dt; // flames accelerate upward
      q.vx += math.sin(q.ph + q.age * 14) * 60 * dt; // and lick sideways
      q.x += q.vx * dt;
      q.y += q.vy * dt;
    }
  }

  @override
  void dispose() {
    sprites.dispose();
    dragon.dispose();
    word.dispose();
    super.dispose();
  }
}
