import 'dart:math' as math;
import 'dart:ui';

// Timeline in seconds, identical to the web intro (intro.js).
const double kPass0 = 0.55;
const double kPass1 = 2.15;
const double kFire0 = 1.95;
const double kIgnite = 2.1;
const double kSlam = 2.5;
const double kWild = 3.05;
const double kEnd = 5.6;

/// The site's three neon colors, as r, g, b.
const List<double> kRed = [255, 45, 61];
const List<double> kPurple = [176, 38, 255];
const List<double> kBlue = [79, 140, 255];

/// Dragonfire start color: saturated, so additive blending never piles up into white.
const List<double> kHot = [255, 30, 80];

/// Wildfire palette: lime at the root, bright green, deep green, then dark smoke.
const List<List<double>> kGreens = [
  [184, 255, 58],
  [80, 255, 120],
  [20, 226, 100],
  [0, 168, 80],
  [0, 100, 60],
  [6, 40, 30],
];

/// The intro backdrop color, shown before the first frame as well.
const Color kIntroBackground = Color(0xFF07050B);

double lerp(double a, double b, double t) => a + (b - a) * t;
double clamp01(double t) => t < 0 ? 0 : (t > 1 ? 1 : t);
double smooth(double t) => t * t * (3 - 2 * t);

List<double> mixRgb(List<double> a, List<double> b, double t) => [
  a[0] + (b[0] - a[0]) * t,
  a[1] + (b[1] - a[1]) * t,
  a[2] + (b[2] - a[2]) * t,
];

/// Blue, purple, red: the site gradient read left to right.
List<double> triRgb(double u) => u < 0.5
    ? mixRgb(kBlue, kPurple, u / 0.5)
    : mixRgb(kPurple, kRed, (u - 0.5) / 0.5);

/// Dragonfire cools from hot red through purple to blue (no white core).
List<double> fireRgb(double f) {
  if (f < 0.15) return mixRgb(kHot, kRed, f / 0.15);
  if (f < 0.45) return mixRgb(kRed, kPurple, (f - 0.15) / 0.3);
  if (f < 0.8) return mixRgb(kPurple, kBlue, (f - 0.45) / 0.35);
  return mixRgb(kBlue, const [18, 26, 80], (f - 0.8) / 0.2);
}

List<double> greenRgb(double f) {
  final x = math.min(0.999, f) * (kGreens.length - 1);
  final i = x.floor();
  return mixRgb(kGreens[i], kGreens[i + 1], x - i);
}

Color rgbColor(List<double> c, [double alpha = 1]) =>
    Color.fromRGBO(c[0].toInt(), c[1].toInt(), c[2].toInt(), alpha);

/// The small seeded generator the web version uses for painted art, so the art repeats exactly.
class Lcg {
  Lcg(this._seed);
  int _seed;

  double next() {
    _seed = (_seed * 16807) % 2147483647;
    return _seed / 2147483647;
  }

  double range(double a, double b) => a + next() * (b - a);
}

/// One particle. [kind] is implied by the pool that owns it.
class Particle {
  double x = 0;
  double y = 0;
  double vx = 0;
  double vy = 0;
  double age = 0;
  double life = 1;
  double r = 1;
  double ph = 0;
  double g = 1;
  double sp = 0;
  int c = 0;
  bool ring = false;
}

/// Fixed-capacity pool: every particle is allocated once, spawning and removing only move indices.
class ParticlePool {
  ParticlePool(int capacity)
    : items = List<Particle>.generate(
        capacity,
        (_) => Particle(),
        growable: false,
      );

  final List<Particle> items;
  int count = 0;

  /// Returns a reset particle, or null when the pool is full (the spawn is simply dropped).
  Particle? spawn() {
    if (count >= items.length) return null;
    final q = items[count++];
    q
      ..x = 0
      ..y = 0
      ..vx = 0
      ..vy = 0
      ..age = 0
      ..life = 1
      ..r = 1
      ..ph = 0
      ..g = 1
      ..sp = 0
      ..c = 0
      ..ring = false;
    return q;
  }

  /// Swap-remove, safe while iterating from the end.
  void removeAt(int i) {
    final last = count - 1;
    final t = items[i];
    items[i] = items[last];
    items[last] = t;
    count = last;
  }

  void clear() => count = 0;
}
