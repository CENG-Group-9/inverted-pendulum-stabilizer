import 'dart:math' as math;
import 'dart:ui';

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/rendering/twin_painter.dart';
import 'package:pendulum_mobile_app/rendering/twin_projection.dart';

const Size _canvas = Size(400, 300);

TwinScene _scene({
  double yaw = TwinCamera.defaultYawDegrees,
  double pitch = TwinCamera.defaultPitchDegrees,
  double zoom = 1,
  double cart = 0,
  double angle = math.pi,
  double? target = 0.1,
  bool neon = false,
  Size size = _canvas,
}) => buildTwinScene(
  camera: TwinCamera(
    canvasSize: size,
    yawDegrees: yaw,
    pitchDegrees: pitch,
    zoom: zoom,
  ),
  cartPositionMeters: cart,
  rodAngleRadians: angle,
  targetCartPositionMeters: target,
  neon: neon,
);

/// Checks that every pair of parts overlapping on screen is painted far to near: a ray from
/// the camera through their overlap must hit the part painted later first. Returns the number
/// of rays checked.
int _expectFarToNear({
  required double yaw,
  required double pitch,
  required double cart,
  required double angle,
  double zoom = 1,
}) {
  final camera = TwinCamera(
    canvasSize: _canvas,
    yawDegrees: yaw,
    pitchDegrees: pitch,
    zoom: zoom,
  );
  final basis = camera.basis();
  final scene = buildTwinScene(
    camera: camera,
    cartPositionMeters: cart,
    rodAngleRadians: angle,
    targetCartPositionMeters: -cart / 2,
  );
  final objects = scene.objects;
  var checked = 0;
  for (var i = 0; i < objects.length; i++) {
    for (var j = i + 1; j < objects.length; j++) {
      final earlier = objects[i];
      final later = objects[j];
      if ({earlier.id, later.id}.containsAll(['rod', 'hub'])) continue;
      final overlap = earlier.screenRect.intersect(later.screenRect);
      if (overlap.width <= 0 || overlap.height <= 0) continue;
      for (final fx in [0.25, 0.5, 0.75]) {
        for (final fy in [0.25, 0.5, 0.75]) {
          final pixel = Offset(
            overlap.left + overlap.width * fx,
            overlap.top + overlap.height * fy,
          );
          final ray = basis.rayThrough(pixel);
          final hitEarlier = earlier.bounds.rayEntry(basis.position, ray);
          final hitLater = later.bounds.rayEntry(basis.position, ray);
          if (hitEarlier == null || hitLater == null) continue;
          checked++;
          expect(
            hitLater,
            lessThanOrEqualTo(hitEarlier + 1e-9),
            reason:
                '${later.id} is painted after ${earlier.id} but is behind it '
                '(yaw $yaw, pitch $pitch, cart $cart, rod $angle, zoom $zoom)',
          );
        }
      }
    }
  }
  return checked;
}

bool _overlapsInside(TwinBounds a, TwinBounds b) {
  for (var axis = 0; axis < 3; axis++) {
    if (a.maxOn(axis) <= b.minOn(axis) + 1e-6 ||
        b.maxOn(axis) <= a.minOn(axis) + 1e-6) {
      return false;
    }
  }
  return true;
}

void main() {
  group('geometry', () {
    for (final cart in [-0.42, -0.2, 0.0, 0.31, 0.42]) {
      for (final angle in [0.0, 0.6, math.pi / 2, 2.4, math.pi, -1.2]) {
        test('no two parts overlap (cart $cart, rod $angle)', () {
          final objects = _scene(
            cart: cart,
            angle: angle,
            target: cart,
          ).objects;
          for (var i = 0; i < objects.length; i++) {
            for (var j = i + 1; j < objects.length; j++) {
              final a = objects[i];
              final b = objects[j];
              final pair = {a.id, b.id};
              // The rod end sits inside its pivot hub; the hub is always painted after it.
              if (pair.containsAll(['rod', 'hub'])) continue;
              expect(
                _overlapsInside(a.bounds, b.bounds),
                isFalse,
                reason: '${a.id} ${a.bounds} overlaps ${b.id} ${b.bounds}',
              );
            }
          }
        });
      }
    }

    test('the legs end under the beam and the belt clears the rail', () {
      final scene = _scene();
      final beam = scene.byId('beam').bounds;
      final rail = scene.byId('rail').bounds;
      for (final id in ['leg-left', 'leg-right']) {
        expect(scene.byId(id).bounds.max.y, lessThanOrEqualTo(beam.min.y));
      }
      for (final object in scene.objects) {
        if (!object.id.startsWith('belt-bottom')) continue;
        expect(object.bounds.min.y, greaterThanOrEqualTo(rail.max.y));
      }
    });
  });

  group('paint order', () {
    test('a hanging rod is painted over the beam behind it', () {
      final scene = _scene(angle: math.pi);
      expect(scene.indexOf('rod'), greaterThan(scene.indexOf('beam')));
      expect(scene.indexOf('rod'), greaterThan(scene.indexOf('rail')));
    });

    test('from behind, the encoder and the plate cover the upright rod', () {
      final scene = _scene(yaw: 180, pitch: 18, angle: 0);
      expect(scene.indexOf('encoder'), greaterThan(scene.indexOf('rod')));
      expect(scene.indexOf('plate'), greaterThan(scene.indexOf('rod')));
    });

    test('the pivot hub is painted after the rod from every angle', () {
      for (var yaw = -180.0; yaw < 180; yaw += 30) {
        for (final pitch in [-10.0, 18.0, 80.0]) {
          for (final angle in [0.0, math.pi / 2, math.pi]) {
            final scene = _scene(yaw: yaw, pitch: pitch, angle: angle);
            expect(
              scene.indexOf('hub'),
              greaterThan(scene.indexOf('rod')),
              reason: 'yaw $yaw pitch $pitch rod $angle',
            );
          }
        }
      }
    });

    test('from above, the belt is painted over the rail', () {
      for (final yaw in [-150.0, -28.0, 0.0, 60.0, 120.0]) {
        final scene = _scene(yaw: yaw, pitch: 18);
        final rail = scene.byId('rail');
        final belts = [
          for (final object in scene.objects)
            if (object.id.startsWith('belt-')) object,
        ];
        expect(belts.length, greaterThanOrEqualTo(10));
        var covering = 0;
        for (final belt in belts) {
          // Pieces past the rail ends never lie over the rail.
          final overRail =
              belt.bounds.min.x >= rail.bounds.min.x &&
              belt.bounds.max.x <= rail.bounds.max.x;
          if (!overRail || !belt.overlapsOnScreen(rail)) continue;
          covering++;
          expect(
            scene.indexOf(belt.id),
            greaterThan(scene.indexOf('rail')),
            reason: '${belt.id} at yaw $yaw',
          );
        }
        expect(covering, greaterThanOrEqualTo(5));
      }
    });

    test('the beam covers the leg tops from above and the legs cover the '
        'beam from below', () {
      final above = _scene(yaw: 0, pitch: 18);
      final below = _scene(yaw: 0, pitch: -10);
      for (final id in ['leg-left', 'leg-right']) {
        expect(above.indexOf('beam'), greaterThan(above.indexOf(id)));
        expect(below.indexOf(id), greaterThan(below.indexOf('beam')));
      }
    });

    test('the wheels cover the rail slots: slots belong to the rail', () {
      final scene = _scene(yaw: 20, pitch: 5);
      expect(scene.byId('rail').decals, contains('slot-front'));
      for (final id in ['wheel-left-front', 'wheel-right-front']) {
        expect(scene.indexOf(id), greaterThan(scene.indexOf('rail')));
      }
    });

    test('slots are only painted on rail faces the camera can see', () {
      expect(_scene(yaw: 0, pitch: 18).byId('rail').decals, [
        'slot-front',
        'slot-top-back',
        'slot-top-front',
      ]);
      expect(_scene(yaw: 180, pitch: 18).byId('rail').decals, [
        'slot-back',
        'slot-top-back',
        'slot-top-front',
      ]);
      expect(_scene(yaw: 0, pitch: -10).byId('rail').decals, [
        'slot-front',
        'slot-bottom-back',
        'slot-bottom-front',
      ]);
    });

    // For every pair of parts that overlap on screen, a ray from the camera through the
    // overlap must hit the part painted later first. This is the bug the user saw while
    // orbiting (one part drawn inside or over another).
    test('every overlapping pair is painted far to near across the orbit', () {
      var checkedPairs = 0;
      for (var yaw = -180.0; yaw < 180; yaw += 10) {
        for (var pitch = -10.0; pitch <= 80; pitch += 10) {
          for (final cart in [-0.42, 0.0, 0.42]) {
            for (final angle in [0.0, math.pi / 2, math.pi]) {
              checkedPairs += _expectFarToNear(
                yaw: yaw,
                pitch: pitch,
                cart: cart,
                angle: angle,
              );
            }
          }
        }
      }
      expect(checkedPairs, greaterThan(10000));
    });

    // Dragging the view down to the rail: the camera passes the heights of the belt, the
    // wheel tops and the plate, where parts are seen edge-on and a wrong order once slipped
    // through a cycle.
    test('the order stays far to near with the camera level with the rail', () {
      var checkedPairs = 0;
      for (var yaw = -180.0; yaw < 180; yaw += 15) {
        for (var step = 0; step <= 50; step++) {
          for (final cart in [-0.3, 0.09, 0.42]) {
            for (final angle in [-1.57, math.pi]) {
              checkedPairs += _expectFarToNear(
                yaw: yaw,
                pitch: step * 0.02,
                cart: cart,
                angle: angle,
              );
            }
          }
        }
      }
      expect(checkedPairs, greaterThan(10000));
    });

    test(
      'a known edge-on view paints the plate before the wheels under it',
      () {
        _expectFarToNear(yaw: 22.4, pitch: 0.7, cart: 0.09, angle: -1.57);
        _expectFarToNear(
          yaw: -73.97967141491054,
          pitch: 0.22037525303813155,
          cart: -0.0296,
          angle: -1.157,
          zoom: 2.2159158169855484,
        );
      },
    );
  });

  group('cost', () {
    test('the scene stays small enough for 60 fps while orbiting', () {
      var most = 0;
      var mostObjects = 0;
      for (var yaw = -180.0; yaw < 180; yaw += 15) {
        for (var pitch = -10.0; pitch <= 80; pitch += 15) {
          for (final neon in [false, true]) {
            final scene = _scene(yaw: yaw, pitch: pitch, neon: neon, zoom: 3);
            mostObjects = math.max(mostObjects, scene.objects.length);
            most = math.max(most, scene.faceCount);
          }
        }
      }
      // ignore: avoid_print
      print('most parts $mostObjects, most paths $most');
      expect(mostObjects, lessThanOrEqualTo(80));
      expect(most, lessThanOrEqualTo(320));
    });

    test('painting the scene in both themes does not throw', () {
      for (final neon in [false, true]) {
        for (final dimmed in [false, true]) {
          final recorder = PictureRecorder();
          TwinPainter(
            cartPositionMeters: 0.2,
            rodAngleRadians: 0.4,
            targetCartPositionMeters: -0.1,
            isDimmed: dimmed,
            neon: neon,
          ).paint(Canvas(recorder), _canvas);
          recorder.endRecording().dispose();
        }
      }
    });
  });

  group('palette', () {
    test('the light theme keeps the original colours of the app', () {
      const light = TwinPalette.light;
      expect(light.rail, const Color(0xFF8A96A3));
      expect(light.steel, const Color(0xFF8A96A3));
      expect(light.stand, const Color(0xFF5D6872));
      expect(light.motorCan, const Color(0xFF30363C));
      expect(light.motorCap, const Color(0xFF5D6872));
      expect(light.cart, const Color(0xFF2F7DD1));
      expect(light.rod, const Color(0xFFD3DAE1));
      expect(light.rodOutline, const Color(0xFF2C333A));
      expect(light.rodOutlinePixels, 1.5);
      expect(light.slot, const Color(0xFF3A4048));
      expect(light.wheel, const Color(0xFF1F2328));
      expect(light.encoder, const Color(0xFF9A8F6A));
      expect(light.endStop, const Color(0xFFC0392B));
      expect(light.bumper, const Color(0xFF1E1E1E));
      expect(light.target, const Color(0xFFF1C40F));
      expect(light.targetStripeAlpha, 0.85);
      expect(light.belt, const Color(0xFF111111));
      expect(light.beltHighlight, isNull);
      expect(light.hub, const Color(0xFF34495E));
      expect(light.floor, const Color(0x1F808080));
      expect(light.grid, const Color(0x33808080));
      expect(light.gridPixels, 0.6);
      expect(light.floorAccent, isNull);
      expect(light.floorPool, isNull);
      expect(light.shadow, const Color(0x24000000));
      expect(light.shadowBlurSigma, 0);
      expect(light.edge, const Color(0x40000000));
      expect(light.rim, isNull);
      expect(light.wrapPulleys, isFalse);
    });

    test('dark rig parts stand out from the dark backdrop, lit faces too', () {
      double luminance(Color color) {
        double linear(double channel) => channel <= 0.04045
            ? channel / 12.92
            : math.pow((channel + 0.055) / 1.055, 2.4).toDouble();
        return 0.2126 * linear(color.r) +
            0.7152 * linear(color.g) +
            0.0722 * linear(color.b);
      }

      double contrast(Color a, Color b) {
        final la = luminance(a);
        final lb = luminance(b);
        return (math.max(la, lb) + 0.05) / (math.min(la, lb) + 0.05);
      }

      Color lit(Color color, WorldPoint normal) {
        final brightness = twinDarkDiffuse(normal);
        return Color.from(
          alpha: 1,
          red: math.min(1, color.r * brightness),
          green: math.min(1, color.g * brightness),
          blue: math.min(1, color.b * brightness),
        );
      }

      const dark = TwinPalette.dark;
      for (final backdrop in [
        TwinPainter.darkBackdropTopColor,
        TwinPainter.darkBackdropBottomColor,
      ]) {
        // The rail is the bright focal part; the stand recedes but still reads.
        for (final (color, top, front) in [
          (dark.rail, 3.0, 3.0),
          (dark.stand, 2.5, 2.0),
        ]) {
          expect(
            contrast(lit(color, const WorldPoint(0, 1, 0)), backdrop),
            greaterThanOrEqualTo(top),
            reason: '$color top on $backdrop',
          );
          expect(
            contrast(lit(color, const WorldPoint(0, 0, 1)), backdrop),
            greaterThanOrEqualTo(front),
            reason: '$color front on $backdrop',
          );
        }
        // Dark materials (motor, belt, wheels, bumpers) read through their light edge.
        expect(
          contrast(dark.beltHighlight!, backdrop),
          greaterThanOrEqualTo(3),
        );
        expect(
          contrast(dark.rim!.withValues(alpha: 1), backdrop),
          greaterThanOrEqualTo(3),
        );
      }
      expect(contrast(dark.beltHighlight!, dark.belt), greaterThanOrEqualTo(3));
      // The stand is darker than the rail, so the rail and the cart draw the eye.
      const front = WorldPoint(0, 0, 1);
      expect(
        luminance(lit(dark.stand, front)),
        lessThan(luminance(lit(dark.rail, front)) * 0.6),
      );
      // Neighbouring box faces separate clearly under the key light.
      expect(
        twinDarkDiffuse(const WorldPoint(0, 1, 0)) -
            twinDarkDiffuse(const WorldPoint(0, 0, 1)),
        greaterThan(0.2),
      );
      expect(
        twinDarkDiffuse(const WorldPoint(-1, 0, 0)) -
            twinDarkDiffuse(const WorldPoint(1, 0, 0)),
        greaterThan(0.25),
      );
    });

    test('dimmed parts stay opaque in the dark theme, see-through in the light '
        'theme as originally', () {
      for (final color in [
        TwinPalette.dark.cart,
        TwinPalette.dark.wheel,
        TwinPalette.dark.encoder,
        TwinPalette.dark.rod,
      ]) {
        final dimmed = twinDimmedColor(color, neon: true, opacity: 0.45);
        // Opaque, so the belt and the rail never show through the cart parts.
        expect(dimmed.a, 1);
        expect(
          dimmed,
          Color.lerp(color, TwinPainter.darkBackdropBottomColor, 0.55),
        );
      }
      const light = Color(0xFF2F7DD1);
      expect(
        twinDimmedColor(light, neon: false, opacity: 0.45),
        light.withValues(alpha: 0.45),
      );
      expect(twinDimmedColor(light, neon: true, opacity: 1), light);
      expect(twinDimmedColor(light, neon: false, opacity: 1), light);
    });

    test(
      'the dark theme uses the site accents on the cart, pivot and target',
      () {
        const dark = TwinPalette.dark;
        expect(dark.cart, const Color(0xFFB026FF));
        expect(dark.hub, const Color(0xFFFF2D3D));
        expect(dark.target, const Color(0xFF4F8CFF));
        expect(dark.shadowBlurSigma, greaterThan(0));
      },
    );
  });
}
