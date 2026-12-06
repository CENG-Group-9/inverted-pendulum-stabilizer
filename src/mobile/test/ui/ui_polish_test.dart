import 'dart:async';
import 'dart:math' as math;

import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pendulum_mobile_app/ui/app_theme.dart';
import 'package:pendulum_mobile_app/logic/command_feedback.dart';
import 'package:pendulum_mobile_app/logic/pendulum_session.dart';
import 'package:pendulum_mobile_app/communication/pendulum_link.dart';
import 'package:pendulum_mobile_app/communication/protocol.dart';
import 'package:pendulum_mobile_app/ui/control_panel.dart';
import 'package:pendulum_mobile_app/ui/home_page.dart';
import 'package:pendulum_mobile_app/ui/status_bar.dart';
import 'package:pendulum_mobile_app/ui/tilt_card.dart';
import 'package:pendulum_mobile_app/rendering/twin_painter.dart';

/// A link the test controls: connected or not, with telemetry on demand.
class _Link implements PendulumLink {
  _Link({required this.isConnected});

  final bool isConnected;
  final StreamController<Telemetry> _telemetry = StreamController.broadcast();

  @override
  Stream<Telemetry> get telemetry => _telemetry.stream;

  @override
  Stream<LinkConnectionState> get connectionStates => const Stream.empty();

  @override
  LinkConnectionState get connectionState => isConnected
      ? LinkConnectionState.connected
      : LinkConnectionState.disconnected;

  @override
  Future<void> connect() async {}

  @override
  Future<void> disconnect() async {}

  @override
  void send(Command command) {}

  @override
  Future<void> dispose() async {
    unawaited(_telemetry.close());
  }

  void emitIdle() => emit(PendulumMode.idle);

  void emit(PendulumMode mode) => _telemetry.add(
    Telemetry(
      cartPositionMeters: 0,
      cartVelocityMetersPerSecond: 0,
      rodAngleRadians: math.pi,
      rodAngularVelocityRadiansPerSecond: 0,
      targetCartPositionMeters: 0,
      mode: mode,
      controller: ControllerKind.lqr,
    ),
  );
}

/// The link of the page [_open] built last.
late _Link _lastLink;

Future<PendulumSession> _open(
  WidgetTester tester, {
  required bool connected,
  Size size = const Size(420, 980),
  ThemeMode themeMode = ThemeMode.dark,
  OrientationSetter? setOrientations,
}) async {
  await tester.binding.setSurfaceSize(size);
  addTearDown(() => tester.binding.setSurfaceSize(null));
  final link = _Link(isConnected: connected);
  _lastLink = link;
  final session = PendulumSession(
    linkFactory: (_) => link,
    useAccelerometer: false,
  );
  await tester.pumpWidget(
    MaterialApp(
      theme: lightTheme(),
      darkTheme: darkTheme(),
      themeMode: themeMode,
      home: HomePage(session: session, setOrientations: setOrientations),
    ),
  );
  await session.start();
  if (connected) link.emitIdle();
  await tester.pump(const Duration(milliseconds: 200));
  await tester.pump();
  return session;
}

BoxDecoration _surface(WidgetTester tester, String label) {
  final box = tester.widget<DecoratedBox>(
    find.descendant(
      of: find.widgetWithText(ControlButton, label),
      matching: find.byKey(const ValueKey('control-surface')),
    ),
  );
  return box.decoration as BoxDecoration;
}

bool _sameRgb(Color a, Color b) =>
    (a.r - b.r).abs() < 0.01 &&
    (a.g - b.g).abs() < 0.01 &&
    (a.b - b.b).abs() < 0.01;

double _contrast(Color a, Color b) {
  final high = math.max(a.computeLuminance(), b.computeLuminance());
  final low = math.min(a.computeLuminance(), b.computeLuminance());
  return (high + 0.05) / (low + 0.05);
}

Future<void> _close(WidgetTester tester, PendulumSession session) async {
  await tester.pumpWidget(const SizedBox());
  session.dispose();
}

void main() {
  group('colour roles in the dark theme', () {
    testWidgets('Left has the blue accent, Center is the plain button', (
      tester,
    ) async {
      final session = await _open(tester, connected: true);
      // The move buttons work only while balancing.
      _lastLink.emit(PendulumMode.stabilize);
      await tester.pump(const Duration(milliseconds: 100));
      final left = _surface(tester, 'Left');
      expect(left.gradient, isNull);
      expect(_sameRgb(left.color!, SiteDark.blue), isTrue);
      expect(
        _sameRgb((left.border! as Border).top.color, SiteDark.blue),
        isTrue,
      );
      expect(left.color!.a, closeTo(0.15, 0.01));
      final center = _surface(tester, 'Center');
      expect(center.color, SiteDark.surface);
      expect((center.border! as Border).top.color, SiteDark.line);
      await _close(tester, session);
    });

    testWidgets('Start carries the gradient, an inactive RL does not', (
      tester,
    ) async {
      final session = await _open(tester, connected: true);
      final hold = _surface(tester, 'Start');
      final gradient = hold.gradient! as LinearGradient;
      expect(gradient.colors, hasLength(3));
      expect(_sameRgb(gradient.colors[0], SiteDark.red), isTrue);
      expect(_sameRgb(gradient.colors[1], SiteDark.purple), isTrue);
      expect(_sameRgb(gradient.colors[2], SiteDark.blue), isTrue);
      expect(hold.boxShadow, isNotEmpty);
      expect(_surface(tester, 'RL').gradient, isNull);
      expect(find.widgetWithText(ControlButton, 'Swing-up'), findsNothing);
      expect(find.widgetWithText(ControlButton, 'Hold upright'), findsNothing);
      await _close(tester, session);
    });

    testWidgets('RESET is solid red with a strong glow', (tester) async {
      final session = await _open(tester, connected: true);
      final stop = _surface(tester, resetLabel);
      expect(_sameRgb(stop.color!, SiteDark.red), isTrue);
      expect(stop.boxShadow, isNotEmpty);
      await _close(tester, session);
    });

    testWidgets('disabled controls are desaturated and have no glow', (
      tester,
    ) async {
      final session = await _open(tester, connected: false);
      for (final label in ['Left', 'Center', 'Start', 'RL']) {
        final decoration = _surface(tester, label);
        expect(decoration.boxShadow ?? const [], isEmpty, reason: label);
        expect(decoration.gradient, isNull, reason: label);
        final border = (decoration.border! as Border).top.color;
        expect(_sameRgb(border, SiteDark.line), isTrue, reason: label);
      }
      await _close(tester, session);
    });

    test('a disabled speed selector drops the selected tint', () {
      final style = darkTheme().segmentedButtonTheme.style!;
      const disabledSelected = {WidgetState.selected, WidgetState.disabled};
      expect(
        style.backgroundColor!.resolve(disabledSelected),
        SiteDark.surface2,
      );
      expect(
        style.foregroundColor!.resolve(disabledSelected)!.a,
        lessThan(0.8),
      );
      final enabled = style.backgroundColor!.resolve({WidgetState.selected})!;
      expect(enabled, isNot(SiteDark.surface2));
    });

    testWidgets('the mode is shown once, in the status bar', (tester) async {
      final session = await _open(tester, connected: true);
      expect(find.text('Mode: Idle'), findsOneWidget);
      expect(find.text('IDLE'), findsNothing);
      expect(find.byKey(const ValueKey('twin-mode-chip')), findsNothing);
      await _close(tester, session);
    });

    testWidgets('status labels are muted, values bright, one type size', (
      tester,
    ) async {
      final session = await _open(
        tester,
        connected: true,
        size: const Size(375, 812),
      );
      final cells = tester
          .widgetList<Text>(
            find.descendant(
              of: find.byType(StatusBar),
              matching: find.byType(Text),
            ),
          )
          .where((text) => text.textSpan != null)
          .toList();
      expect(cells, isNotEmpty);
      final sizes = <double?>{};
      var checked = false;
      for (final cell in cells) {
        final spans = (cell.textSpan! as TextSpan).children!.cast<TextSpan>();
        for (final span in spans) {
          sizes.add(span.style?.fontSize);
        }
        if (cell.textSpan!.toPlainText().startsWith('Position ')) {
          expect(spans.first.style!.color, SiteDark.muted);
          expect(spans.last.style!.color, SiteDark.text);
          checked = true;
        }
      }
      expect(checked, isTrue);
      expect(sizes, hasLength(1));
      await _close(tester, session);
    });

    testWidgets('no tilt sensor is a muted note, not a red alarm', (
      tester,
    ) async {
      final session = await _open(tester, connected: true);
      await tester.pump(const Duration(milliseconds: 1100));
      final detail = tester.widget<Text>(
        find.byKey(const ValueKey('tilt-detail')),
      );
      expect(detail.data, tiltUnavailableText);
      expect(detail.style!.color, SiteDark.muted);
      expect(
        find.descendant(
          of: find.byKey(const ValueKey('tilt-card')),
          matching: find.byIcon(Icons.info_outline),
        ),
        findsOneWidget,
      );
      await _close(tester, session);
    });
  });

  group('the light theme keeps the original dc5b021 colours', () {
    // The app before the site theme: ThemeData(colorScheme: fromSeed(Colors.blue), M3).
    final scheme = ColorScheme.fromSeed(seedColor: Colors.blue);

    test('the scheme is the original blue seed scheme', () {
      final theme = lightTheme();
      expect(theme.colorScheme, scheme);
      expect(theme.extension<BalerionColors>()!.neon, isFalse);
      final original = ThemeData(colorScheme: scheme, useMaterial3: true);
      expect(theme.scaffoldBackgroundColor, original.scaffoldBackgroundColor);
      expect(theme.appBarTheme, original.appBarTheme);
      expect(theme.cardTheme, original.cardTheme);
      // The segmented buttons get the site font only; their colours stay Material's.
      final segments = theme.segmentedButtonTheme.style!;
      expect(segments.backgroundColor, isNull);
      expect(segments.foregroundColor, isNull);
      expect(segments.side, isNull);
      expect(segments.iconColor, isNull);
      expect(theme.switchTheme, original.switchTheme);
      expect(theme.dividerColor, original.dividerColor);
    });

    testWidgets(
      'buttons have the original filled / tonal / outlined / danger roles',
      (tester) async {
        final session = await _open(
          tester,
          connected: true,
          themeMode: ThemeMode.light,
        );
        expect(_surface(tester, 'Start').color, scheme.primaryContainer);
        expect(_surface(tester, 'RL').color, scheme.primaryContainer);
        expect(_surface(tester, resetLabel).color, Colors.red.shade700);
        // No tilt sensor in the test, so the gyro button is blocked: the original grey.
        expect(
          _surface(tester, 'Activate gyro').color,
          scheme.onSurface.withValues(alpha: 0.08),
        );
        // While balancing the move buttons are tonal.
        _lastLink.emit(PendulumMode.stabilize);
        await tester.pump(const Duration(milliseconds: 100));
        for (final label in ['Left', 'Center', 'Right']) {
          final surface = _surface(tester, label);
          expect(surface.color, scheme.secondaryContainer, reason: label);
          expect(surface.border, isNull, reason: label);
        }
        for (final label in [
          'Left',
          'Center',
          'Right',
          'Start',
          'RL',
          resetLabel,
        ]) {
          final surface = _surface(tester, label);
          expect(surface.gradient, isNull, reason: label);
          expect(surface.boxShadow ?? const [], isEmpty, reason: label);
        }
        // The active controller (idle, so not blocked): primary fill with an onSurface ring.
        _lastLink.emit(PendulumMode.idle);
        await tester.pump(const Duration(milliseconds: 100));
        final active = _surface(tester, 'LQR');
        expect(active.color, scheme.primary);
        expect((active.border! as Border).top.color, scheme.onSurface);
        expect((active.border! as Border).top.width, 3);
        await _close(tester, session);
      },
    );

    testWidgets('blocked buttons use the original grey', (tester) async {
      final session = await _open(
        tester,
        connected: false,
        themeMode: ThemeMode.light,
      );
      final left = _surface(tester, 'Left');
      expect(left.color, scheme.onSurface.withValues(alpha: 0.08));
      expect(left.border, isNull);
      await _close(tester, session);
    });

    testWidgets('page, cards, status line, tilt card and twin frame', (
      tester,
    ) async {
      final session = await _open(
        tester,
        connected: true,
        themeMode: ThemeMode.light,
      );
      final context = tester.element(find.byType(HomePage));
      expect(Theme.of(context).colorScheme, scheme);

      // The status bar is a plain Material card.
      expect(
        find.descendant(
          of: find.byType(StatusBar),
          matching: find.byType(Card),
        ),
        findsOneWidget,
      );
      // No mode pill: 'Mode: Idle' in the normal text colour.
      final mode = tester.widget<Text>(find.text('Mode: Idle'));
      for (final span in (mode.textSpan! as TextSpan).children!) {
        expect((span as TextSpan).style!.color, isNull);
      }

      final line = tester.widget<Container>(
        find.byKey(const ValueKey('command-status-line')),
      );
      final lineBox = line.decoration! as BoxDecoration;
      expect(lineBox.color, scheme.onSurfaceVariant.withValues(alpha: 0.1));
      expect(lineBox.border, isNull);
      expect(lineBox.borderRadius, BorderRadius.circular(8));

      final tilt = tester.widget<Container>(
        find.byKey(const ValueKey('tilt-card')),
      );
      final tiltBox = tilt.decoration! as BoxDecoration;
      expect(tiltBox.color, scheme.surfaceContainerHighest);
      expect(tiltBox.border, isNull);
      expect(tiltBox.boxShadow, isNull);

      final frame = tester.widget<DecoratedBox>(
        find.byKey(const ValueKey('twin-frame')),
      );
      final frameBox = frame.decoration as BoxDecoration;
      expect(frameBox.color, isNull);
      expect(frameBox.gradient, isNull);
      expect(
        (frameBox.border! as Border).top.color,
        Theme.of(context).dividerColor,
      );

      // The title is plain text: no gradient mask anywhere on the page.
      expect(find.byType(ShaderMask), findsNothing);
      expect(find.byKey(const ValueKey('twin-mode-chip')), findsNothing);
      await _close(tester, session);
    });

    for (final compact in [false, true]) {
      testWidgets('a fault is not shown in the status bar '
          '(${compact ? 'landscape' : 'portrait'})', (tester) async {
        for (final (theme, neon) in [
          (lightTheme(), false),
          (darkTheme(), true),
        ]) {
          await tester.pumpWidget(
            MaterialApp(
              key: ValueKey(neon),
              theme: theme,
              home: Scaffold(
                body: StatusBar(
                  connectionState: LinkConnectionState.connected,
                  compact: compact,
                  telemetry: const Telemetry(
                    cartPositionMeters: 0,
                    cartVelocityMetersPerSecond: 0,
                    rodAngleRadians: math.pi,
                    rodAngularVelocityRadiansPerSecond: 0,
                    targetCartPositionMeters: 0,
                    controller: ControllerKind.lqr,
                    mode: PendulumMode.fault,
                  ),
                ),
              ),
            ),
          );
          expect(find.textContaining('Fault:'), findsNothing);
          // The mode still says so.
          expect(find.text('Mode: Fault'), findsOneWidget);
        }
      });
    }
  });

  group('landscape and button rows', () {
    for (final themeMode in [ThemeMode.dark, ThemeMode.light]) {
      testWidgets(
        'the link selector lines up with the cards below ($themeMode)',
        (tester) async {
          final session = await _open(
            tester,
            connected: true,
            size: const Size(812, 375),
            themeMode: themeMode,
          );
          final selector = tester.getRect(
            find.byType(SegmentedButton<LinkKind>),
          );
          final status = tester.getRect(find.byType(StatusBar));
          expect(selector.left, closeTo(status.left, 0.5));
          // It fills the row up to the rotate button.
          final rotate = tester.getRect(
            find.byKey(const ValueKey('rotate-toggle')),
          );
          expect(rotate.left - selector.right, lessThanOrEqualTo(4.5));
          expect(tester.takeException(), isNull);
          await _close(tester, session);
        },
      );
    }

    for (final size in const [
      Size(375, 812),
      Size(812, 375),
      Size(740, 360),
      Size(1000, 1400),
    ]) {
      testWidgets('each button row shows icons on all its buttons or on none '
          '(${size.width.toInt()}x${size.height.toInt()})', (tester) async {
        final session = await _open(tester, connected: true, size: size);
        for (final row in const [
          ['Left', 'Center', 'Right'],
          ['Start', 'RL', 'LQR'],
        ]) {
          ControlButton button(String label) => tester.widget<ControlButton>(
            find.byWidgetPredicate(
              (widget) => widget is ControlButton && widget.label == label,
            ),
          );
          // An active button swaps its icon for a check mark, so only the others are compared.
          final withIcon = [
            for (final label in row)
              if (!button(label).isActive)
                find
                    .descendant(
                      of: find.byWidgetPredicate(
                        (widget) =>
                            widget is ControlButton && widget.label == label,
                      ),
                      matching: find.byType(Icon),
                    )
                    .evaluate()
                    .isNotEmpty,
          ];
          expect(withIcon.toSet(), hasLength(1), reason: '$row $withIcon');
        }
        // A wide page has room for every icon.
        if (size.width >= 1000) {
          expect(
            find.descendant(
              of: find.byWidgetPredicate(
                (widget) => widget is ControlButton && widget.label == 'Start',
              ),
              matching: find.byIcon(Icons.play_arrow),
            ),
            findsOneWidget,
          );
        }
        expect(tester.takeException(), isNull);
        await _close(tester, session);
      });
    }
  });

  group('rotate button', () {
    testWidgets(
      'portrait locks landscape, landscape locks portrait, long press is auto',
      (tester) async {
        final calls = <List<DeviceOrientation>>[];
        final session = await _open(
          tester,
          connected: true,
          size: const Size(375, 812),
          setOrientations: (orientations) async => calls.add(orientations),
        );
        expect(find.byTooltip('Rotate'), findsOneWidget);
        expect(find.byIcon(Icons.screen_rotation), findsOneWidget);

        await tester.tap(find.byKey(const ValueKey('rotate-toggle')));
        await tester.pump();
        expect(calls.single, landscapeOrientations);
        expect(find.byIcon(Icons.screen_lock_rotation), findsOneWidget);

        // The phone turned: now it is landscape, where the button sits beside the link selector.
        await tester.binding.setSurfaceSize(const Size(812, 375));
        await tester.pump(const Duration(milliseconds: 200));
        expect(find.byType(AppBar), findsNothing);
        expect(find.byKey(const ValueKey('rotate-toggle')), findsOneWidget);
        await tester.tap(find.byKey(const ValueKey('rotate-toggle')));
        await tester.pump();
        expect(calls.last, portraitOrientations);
        expect(calls, hasLength(2));

        await tester.longPress(find.byKey(const ValueKey('rotate-toggle')));
        await tester.pump();
        expect(calls.last, autoOrientations);
        expect(find.byIcon(Icons.screen_rotation), findsOneWidget);
        expect(find.byIcon(Icons.screen_lock_rotation), findsNothing);
        expect(tester.takeException(), isNull);

        await _close(tester, session);
      },
    );

    testWidgets('a setter that throws does not break the button', (
      tester,
    ) async {
      final session = await _open(
        tester,
        connected: true,
        size: const Size(375, 812),
        setOrientations: (_) => throw PlatformException(code: 'unsupported'),
      );
      await tester.tap(find.byKey(const ValueKey('rotate-toggle')));
      await tester.pump();
      expect(tester.takeException(), isNull);
      await _close(tester, session);
    });

    testWidgets('the app bar shows the title without a subtitle', (
      tester,
    ) async {
      final session = await _open(
        tester,
        connected: true,
        size: const Size(412, 915),
      );
      expect(find.text('Balerion'), findsNothing);
      expect(find.text('Inverted Pendulum'), findsOneWidget);
      expect(tester.takeException(), isNull);
      await _close(tester, session);
    });
  });

  test('the dark belt and rig parts stand out from the twin backdrop', () {
    // The dark rig is lit: the aluminium stand and rail stand out on their own, while the dark
    // parts (belt rubber, motor can) are separated by their lit edge and silhouette rim.
    for (final backdrop in [
      TwinPainter.darkBackdropTopColor,
      TwinPainter.darkBackdropBottomColor,
    ]) {
      expect(
        _contrast(TwinPainter.darkSteelColor, backdrop),
        greaterThanOrEqualTo(3),
      );
      expect(
        _contrast(TwinPainter.darkStandColor, backdrop),
        greaterThanOrEqualTo(3),
      );
      expect(
        _contrast(TwinPainter.darkBeltEdgeColor, backdrop),
        greaterThanOrEqualTo(3),
      );
      expect(
        _contrast(TwinPainter.darkRimColor, backdrop),
        greaterThanOrEqualTo(3),
      );
    }
    // The belt edge separates the belt from the rail and from itself.
    expect(
      _contrast(TwinPainter.darkBeltColor, TwinPainter.darkBeltEdgeColor),
      greaterThanOrEqualTo(3),
    );
  });
}
