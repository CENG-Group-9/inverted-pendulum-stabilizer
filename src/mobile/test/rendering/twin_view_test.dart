import 'package:flutter/gestures.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pendulum_mobile_app/rendering/twin_painter.dart';
import 'package:pendulum_mobile_app/rendering/twin_projection.dart';
import 'package:pendulum_mobile_app/rendering/twin_view.dart';

const Duration _doubleTapTimeout = Duration(milliseconds: 500);

TwinPainter _painter(WidgetTester tester) =>
    tester
            .widget<CustomPaint>(
              find.byWidgetPredicate(
                (widget) =>
                    widget is CustomPaint && widget.painter is TwinPainter,
              ),
            )
            .painter!
        as TwinPainter;

Future<void> _open(WidgetTester tester) => tester.pumpWidget(
  const MaterialApp(
    home: Scaffold(
      body: SizedBox(
        width: 400,
        height: 500,
        child: TwinView(
          cartPositionMeters: 0.126,
          rodAngleRadians: 0.35,
          targetCartPositionMeters: -0.084,
          isDimmed: false,
        ),
      ),
    ),
  ),
);

void main() {
  testWidgets('starts at the default view', (tester) async {
    await _open(tester);
    expect(_painter(tester).yawDegrees, TwinCamera.defaultYawDegrees);
    expect(_painter(tester).pitchDegrees, TwinCamera.defaultPitchDegrees);
    expect(_painter(tester).zoom, 1);
  });

  testWidgets('dragging with one finger orbits the camera', (tester) async {
    await _open(tester);
    final centre = tester.getCenter(find.byType(TwinView));

    await tester.dragFrom(centre, const Offset(100, 0));
    await tester.pump();
    expect(_painter(tester).yawDegrees, isNot(TwinCamera.defaultYawDegrees));
    expect(_painter(tester).pitchDegrees, TwinCamera.defaultPitchDegrees);

    final yawAfterHorizontal = _painter(tester).yawDegrees;
    await tester.dragFrom(centre, const Offset(0, 80));
    await tester.pump();
    expect(
      _painter(tester).pitchDegrees,
      greaterThan(TwinCamera.defaultPitchDegrees),
    );
    expect(_painter(tester).yawDegrees, closeTo(yawAfterHorizontal, 1e-6));
    await tester.pump(_doubleTapTimeout);
  });

  testWidgets('a long drag keeps pitch inside the clamp', (tester) async {
    await _open(tester);
    final centre = tester.getCenter(find.byType(TwinView));
    await tester.dragFrom(centre, const Offset(0, 400));
    await tester.pump();
    expect(_painter(tester).pitchDegrees, TwinCamera.maximumPitchDegrees);
    await tester.dragFrom(centre, const Offset(0, -400));
    await tester.dragFrom(centre, const Offset(0, -400));
    await tester.pump();
    expect(_painter(tester).pitchDegrees, TwinCamera.minimumPitchDegrees);
    await tester.pump(_doubleTapTimeout);
  });

  testWidgets('pinching zooms within the clamp', (tester) async {
    await _open(tester);
    final centre = tester.getCenter(find.byType(TwinView));
    final first = await tester.startGesture(
      centre - const Offset(20, 0),
      pointer: 1,
    );
    final second = await tester.startGesture(
      centre + const Offset(20, 0),
      pointer: 2,
    );
    await first.moveTo(centre - const Offset(60, 0));
    await second.moveTo(centre + const Offset(60, 0));
    await tester.pump();
    expect(_painter(tester).zoom, greaterThan(1.2));
    expect(_painter(tester).zoom, lessThanOrEqualTo(TwinCamera.maximumZoom));
    await first.moveTo(centre - const Offset(190, 0));
    await second.moveTo(centre + const Offset(190, 0));
    await tester.pump();
    expect(_painter(tester).zoom, TwinCamera.maximumZoom);
    await first.up();
    await second.up();
    await tester.pump(_doubleTapTimeout);
  });

  testWidgets('double tap resets the view', (tester) async {
    await _open(tester);
    final centre = tester.getCenter(find.byType(TwinView));
    await tester.dragFrom(centre, const Offset(120, 60));
    await tester.pump();
    expect(_painter(tester).yawDegrees, isNot(TwinCamera.defaultYawDegrees));

    await tester.tapAt(centre);
    await tester.pump(const Duration(milliseconds: 50));
    await tester.tapAt(centre);
    await tester.pump(const Duration(milliseconds: 400));
    expect(_painter(tester).yawDegrees, TwinCamera.defaultYawDegrees);
    expect(_painter(tester).pitchDegrees, TwinCamera.defaultPitchDegrees);
    expect(_painter(tester).zoom, 1);
  });

  testWidgets('double click with a mouse resets the view', (tester) async {
    await _open(tester);
    final centre = tester.getCenter(find.byType(TwinView));
    final drag = await tester.startGesture(
      centre,
      kind: PointerDeviceKind.mouse,
      buttons: kPrimaryMouseButton,
    );
    await drag.moveBy(const Offset(90, 40));
    await tester.pump();
    await drag.up();
    await tester.pump();
    expect(_painter(tester).yawDegrees, isNot(TwinCamera.defaultYawDegrees));

    for (var click = 0; click < 2; click++) {
      final gesture = await tester.startGesture(
        centre,
        kind: PointerDeviceKind.mouse,
        buttons: kPrimaryMouseButton,
      );
      await tester.pump(const Duration(milliseconds: 40));
      await gesture.up();
      await tester.pump(const Duration(milliseconds: 80));
    }
    expect(_painter(tester).yawDegrees, TwinCamera.defaultYawDegrees);
    expect(_painter(tester).pitchDegrees, TwinCamera.defaultPitchDegrees);
    expect(_painter(tester).zoom, 1);
    await tester.pump(_doubleTapTimeout);
  });

  testWidgets('two touch taps right after a drag and a pinch reset the view', (
    tester,
  ) async {
    await _open(tester);
    final centre = tester.getCenter(find.byType(TwinView));
    await tester.dragFrom(centre, const Offset(-80, -50));
    final first = await tester.startGesture(
      centre - const Offset(20, 0),
      pointer: 11,
    );
    final second = await tester.startGesture(
      centre + const Offset(20, 0),
      pointer: 12,
    );
    await first.moveTo(centre - const Offset(60, 0));
    await second.moveTo(centre + const Offset(60, 0));
    await tester.pump();
    await first.up();
    await second.up();
    await tester.pump();
    expect(_painter(tester).zoom, greaterThan(1));
    expect(_painter(tester).yawDegrees, isNot(TwinCamera.defaultYawDegrees));

    await tester.tapAt(centre + const Offset(5, 3));
    await tester.pump(const Duration(milliseconds: 120));
    await tester.tapAt(centre + const Offset(8, 5));
    await tester.pump();
    expect(_painter(tester).yawDegrees, TwinCamera.defaultYawDegrees);
    expect(_painter(tester).pitchDegrees, TwinCamera.defaultPitchDegrees);
    expect(_painter(tester).zoom, 1);
    await tester.pump(_doubleTapTimeout);
  });

  testWidgets('two slow taps and a drag-end do not reset the view', (
    tester,
  ) async {
    await _open(tester);
    final centre = tester.getCenter(find.byType(TwinView));
    await tester.dragFrom(centre, const Offset(100, 0));
    await tester.pump();
    final dragged = _painter(tester).yawDegrees;
    await tester.dragFrom(centre, const Offset(10, 60));
    await tester.tapAt(centre);
    await tester.pump(const Duration(milliseconds: 600));
    await tester.tapAt(centre);
    await tester.pump(const Duration(milliseconds: 600));
    expect(_painter(tester).yawDegrees, isNot(TwinCamera.defaultYawDegrees));
    expect(dragged, isNot(TwinCamera.defaultYawDegrees));
  });

  for (final brightness in Brightness.values) {
    testWidgets('the gesture hint and the twin follow the $brightness theme', (
      tester,
    ) async {
      final theme = ThemeData(
        colorScheme: ColorScheme.fromSeed(
          seedColor: Colors.blue,
          brightness: brightness,
        ),
        useMaterial3: true,
      );
      await tester.pumpWidget(
        MaterialApp(
          theme: theme,
          home: const Scaffold(
            body: SizedBox(
              width: 400,
              height: 500,
              child: TwinView(
                cartPositionMeters: 0,
                rodAngleRadians: 0,
                isDimmed: false,
              ),
            ),
          ),
        ),
      );
      final dark = brightness == Brightness.dark;
      expect(_painter(tester).neon, dark);
      final hint = tester.widget<Positioned>(
        find.byKey(const ValueKey('twin-gesture-hint')),
      );
      final text = tester.widget<Text>(
        find.text('Drag: rotate · Pinch: zoom · Double-tap: reset'),
      );
      if (dark) {
        expect(hint.left, 10);
        expect(hint.bottom, 3);
        expect(text.style!.fontSize, 9);
      } else {
        // The original light-theme hint.
        expect(hint.left, 8);
        expect(hint.bottom, 6);
        expect(text.style!.fontSize, 10);
        expect(
          text.style!.color,
          theme.colorScheme.onSurface.withValues(alpha: 0.5),
        );
      }
    });
  }
}
