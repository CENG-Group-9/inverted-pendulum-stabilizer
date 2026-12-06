import 'dart:ui';

import 'package:flutter_test/flutter_test.dart';
import 'package:pendulum_mobile_app/rendering/twin_projection.dart';

const Size _canvas = Size(400, 500);
const WorldPoint _railEnd = WorldPoint(0.4, 0.47, 0);
const WorldPoint _rodTip = WorldPoint(0, 0.85, 0.09);

void main() {
  test('the default view centres the fitted rig', () {
    const camera = TwinCamera(canvasSize: _canvas);
    final points = [
      for (final p in TwinCamera.fitPoints) camera.project(p).offset,
    ];
    final left = points.map((p) => p.dx).reduce((a, b) => a < b ? a : b);
    final right = points.map((p) => p.dx).reduce((a, b) => a > b ? a : b);
    final top = points.map((p) => p.dy).reduce((a, b) => a < b ? a : b);
    final bottom = points.map((p) => p.dy).reduce((a, b) => a > b ? a : b);
    expect((left + right) / 2, closeTo(200, 1e-6));
    expect((top + bottom) / 2, closeTo(250, 1e-6));
  });

  for (final size in const [Size(359, 280), Size(600, 300), Size(400, 500)]) {
    test('the default camera fits the whole rig in $size', () {
      final camera = TwinCamera(canvasSize: size);
      final view = Offset.zero & size;
      const rodTipUp = WorldPoint(0, 0.47 + 0.024 + 0.006 + 0.33, 0.09);
      const rodTipDown = WorldPoint(0, 0.47 + 0.024 + 0.006 - 0.33, 0.09);
      final keyPoints = [
        const WorldPoint(-0.5, 0.47, 0),
        const WorldPoint(0.5, 0.47, 0),
        for (final x in [-0.385, -0.335, 0.335, 0.385])
          for (final z in [-0.12, 0.12]) WorldPoint(x, 0, z),
        rodTipUp,
        rodTipDown,
      ];
      for (final point in keyPoints) {
        final offset = camera.project(point).offset;
        expect(view.contains(offset), isTrue, reason: '$offset not in $view');
      }
    });
  }

  test('yaw moves the projected points and a full turn comes back', () {
    const front = TwinCamera(canvasSize: _canvas, yawDegrees: 0);
    const turned = TwinCamera(canvasSize: _canvas, yawDegrees: 70);
    expect(
      (front.project(_railEnd).offset - turned.project(_railEnd).offset)
          .distance,
      greaterThan(20),
    );

    final full = front.orbitedBy(deltaYawDegrees: 360);
    expect(
      (front.project(_railEnd).offset - full.project(_railEnd).offset).distance,
      lessThan(1e-6),
    );
  });

  test(
    'yaw covers the whole circle: from behind the rail runs the other way',
    () {
      const front = TwinCamera(canvasSize: _canvas, yawDegrees: 0);
      const behind = TwinCamera(canvasSize: _canvas, yawDegrees: 180);
      final frontX = front.project(_railEnd).offset.dx - 200;
      final behindX = behind.project(_railEnd).offset.dx - 200;
      expect(frontX, greaterThan(0));
      expect(behindX, lessThan(0));
    },
  );

  test('pitch moves the projected points', () {
    const low = TwinCamera(canvasSize: _canvas, pitchDegrees: 5);
    const high = TwinCamera(canvasSize: _canvas, pitchDegrees: 60);
    // Looking more from above pushes the raised rod tip up the screen less.
    expect(
      (low.project(_rodTip).offset.dy - high.project(_rodTip).offset.dy).abs(),
      greaterThan(20),
    );
  });

  test('pitch is clamped to -10..80 degrees', () {
    const camera = TwinCamera(canvasSize: _canvas);
    expect(camera.orbitedBy(deltaPitchDegrees: 500).pitchDegrees, 80);
    expect(camera.orbitedBy(deltaPitchDegrees: -500).pitchDegrees, -10);
    expect(
      camera.orbitedBy(deltaPitchDegrees: 10).pitchDegrees,
      closeTo(28, 1e-9),
    );
  });

  test('yaw wraps into [-180, 180)', () {
    const camera = TwinCamera(canvasSize: _canvas, yawDegrees: 170);
    expect(
      camera.orbitedBy(deltaYawDegrees: 30).yawDegrees,
      closeTo(-160, 1e-9),
    );
    expect(
      camera.orbitedBy(deltaYawDegrees: -400).yawDegrees,
      closeTo(-230 + 360, 1e-9),
    );
  });

  test('zoom is clamped and scales the picture about the centre', () {
    const camera = TwinCamera(canvasSize: _canvas);
    expect(camera.withZoom(100).zoom, TwinCamera.maximumZoom);
    expect(camera.withZoom(0.01).zoom, TwinCamera.minimumZoom);

    final normal = camera.project(_railEnd).offset - const Offset(200, 250);
    final zoomed =
        camera.withZoom(2).project(_railEnd).offset - const Offset(200, 250);
    expect(zoomed.distance, closeTo(normal.distance * 2, 1e-6));
  });

  test('nearer points have a smaller depth', () {
    const camera = TwinCamera(
      canvasSize: _canvas,
      yawDegrees: 0,
      pitchDegrees: 0,
    );
    final near = camera.project(const WorldPoint(0, 0.46, 0.5));
    final far = camera.project(const WorldPoint(0, 0.46, -0.5));
    expect(near.depth, lessThan(far.depth));
  });

  test('the default view is the reset view', () {
    final moved = const TwinCamera(canvasSize: _canvas)
        .orbitedBy(deltaYawDegrees: 123, deltaPitchDegrees: 40)
        .withZoom(2);
    const reset = TwinCamera(canvasSize: _canvas);
    expect(moved.yawDegrees, isNot(reset.yawDegrees));
    expect(reset.yawDegrees, TwinCamera.defaultYawDegrees);
    expect(reset.pitchDegrees, TwinCamera.defaultPitchDegrees);
    expect(reset.zoom, 1);
  });

  test('the per-paint basis projects exactly like the camera', () {
    for (final yaw in [-170.0, -28.0, 0.0, 95.0]) {
      for (final pitch in [-10.0, 18.0, 80.0]) {
        final camera = TwinCamera(
          canvasSize: _canvas,
          yawDegrees: yaw,
          pitchDegrees: pitch,
          zoom: 1.7,
        );
        final basis = camera.basis();
        for (final point in [
          _railEnd,
          _rodTip,
          const WorldPoint(-0.3, 0, 0.1),
        ]) {
          final direct = camera.project(point);
          final fast = basis.project(point);
          expect((direct.offset - fast.offset).distance, lessThan(1e-9));
          expect(fast.depth, closeTo(direct.depth, 1e-12));
          expect(basis.depthOf(point), closeTo(direct.depth, 1e-12));
          // A ray through the projected pixel passes through the point.
          final ray = basis.rayThrough(fast.offset);
          final t = fast.depth;
          expect(basis.position.x + ray.x * t, closeTo(point.x, 1e-9));
          expect(basis.position.y + ray.y * t, closeTo(point.y, 1e-9));
          expect(basis.position.z + ray.z * t, closeTo(point.z, 1e-9));
        }
      }
    }
  });
}
