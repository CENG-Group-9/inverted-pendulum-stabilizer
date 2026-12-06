import 'package:flutter/services.dart';
import 'package:flutter/widgets.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart' show Theme, ThemeData;
import 'package:pendulum_mobile_app/ui/intro/balerion_intro.dart';
import 'package:pendulum_mobile_app/ui/intro/intro_particles.dart';
import 'package:pendulum_mobile_app/ui/intro/intro_sound.dart';

/// Fake that follows the real service's contract: every cue fires once, when its time is reached.
class FakeSound implements IntroSound {
  FakeSound({this.failing = false});
  final bool failing;
  int starts = 0;
  int disposes = 0;
  double lastGain = 1;
  final List<double> gains = [];
  final Map<String, double> firedAt = {};
  final Map<String, int> fireCount = {};

  void _maybeThrow() {
    if (failing) throw StateError('no audio device');
  }

  @override
  void start() {
    starts++;
    _maybeThrow();
  }

  @override
  void update(double seconds) {
    for (final c in kIntroCues) {
      if (seconds >= c.at && !firedAt.containsKey(c.asset)) {
        firedAt[c.asset] = seconds;
        fireCount[c.asset] = (fireCount[c.asset] ?? 0) + 1;
      }
    }
    _maybeThrow();
  }

  @override
  void fadeTo(double gain) {
    lastGain = gain;
    gains.add(gain);
    _maybeThrow();
  }

  @override
  void dispose() {
    disposes++;
    _maybeThrow();
  }
}

Widget host(FakeSound sound, {bool disableAnimations = false}) {
  return MediaQuery(
    data: MediaQueryData(disableAnimations: disableAnimations),
    child: Directionality(
      textDirection: TextDirection.ltr,
      child: BalerionIntroOverlay(
        soundFactory: () => sound,
        child: const SizedBox.expand(),
      ),
    ),
  );
}

void main() {
  test('cue list: names, start times and volumes match the site', () {
    final byName = {for (final c in kIntroCues) c.asset: c};
    expect(byName.length, 7);
    expect(byName['ambience']!.at, 0);
    expect(byName['ambience']!.volume, 0.55);
    expect(byName['wing']!.at, kPass0);
    expect(byName['wing']!.volume, 0.9);
    expect(byName['roar']!.at, 1.5);
    expect(byName['roar']!.volume, 0.4);
    expect(byName['breath']!.at, kFire0);
    expect(byName['breath']!.volume, 0.8);
    expect(byName['ignite']!.at, closeTo(kIgnite + 0.05, 1e-9));
    expect(byName['ignite']!.volume, 0.45);
    expect(byName['impact']!.at, closeTo(kSlam - 0.02, 1e-9));
    expect(byName['impact']!.volume, 0.9);
    expect(byName['wildfire']!.at, closeTo(kWild - 0.05, 1e-9));
    expect(byName['wildfire']!.volume, 0.8);
  });

  testWidgets(
    'starts once, cues fire once on the intro clock, fade then dispose at the end',
    (tester) async {
      final sound = FakeSound();
      await tester.pumpWidget(host(sound));
      expect(sound.starts, 1);

      await tester.pump(const Duration(milliseconds: 100));
      expect(sound.firedAt.keys.toSet(), {'ambience'});

      await tester.pump(const Duration(milliseconds: 600)); // t = 0.7
      expect(sound.firedAt.keys.toSet(), {'ambience', 'wing'});
      expect(sound.firedAt['wing']!, greaterThanOrEqualTo(kPass0));
      expect(sound.firedAt['wing']!, lessThan(kPass0 + 0.2));

      await tester.pump(
        const Duration(milliseconds: 4000),
      ); // t = 4.7, every cue is due
      expect(sound.firedAt.length, 7);
      expect(sound.fireCount.values.every((n) => n == 1), isTrue);
      expect(sound.disposes, 0);

      await tester.pump(
        const Duration(milliseconds: 1000),
      ); // t = 5.7 > kEnd: fade begins
      await tester.pump(const Duration(milliseconds: 200));
      expect(sound.gains, isNotEmpty);
      expect(sound.lastGain, lessThan(1));
      expect(sound.disposes, 0);

      await tester.pump(const Duration(milliseconds: 300));
      await tester.pump(const Duration(milliseconds: 100));
      expect(sound.disposes, 1);
      expect(find.byType(BalerionIntro), findsNothing);
    },
  );

  testWidgets('early end (app hidden) cuts the sound at once, no more cues', (
    tester,
  ) async {
    final sound = FakeSound();
    await tester.pumpWidget(host(sound));
    await tester.pump(const Duration(milliseconds: 1000));
    final firedBefore = sound.firedAt.length;
    tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.hidden);
    expect(sound.disposes, 1);
    tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.resumed);
    await tester.pump(const Duration(milliseconds: 16));
    await tester.pump(const Duration(milliseconds: 600));
    await tester.pump(const Duration(milliseconds: 100));
    expect(sound.disposes, 1);
    expect(sound.firedAt.length, firedBefore); // nothing fires after the cut
    expect(find.byType(BalerionIntro), findsNothing);
  });

  testWidgets('removing the intro mid-way disposes the sound', (tester) async {
    final sound = FakeSound();
    await tester.pumpWidget(host(sound));
    await tester.pump(const Duration(milliseconds: 500));
    await tester.pumpWidget(const SizedBox());
    expect(sound.disposes, 1);
  });

  testWidgets('disableAnimations: no intro and no sound', (tester) async {
    final sound = FakeSound();
    await tester.pumpWidget(host(sound, disableAnimations: true));
    await tester.pump(const Duration(seconds: 1));
    expect(sound.starts, 0);
    expect(sound.firedAt, isEmpty);
    expect(find.byType(BalerionIntro), findsNothing);
  });

  testWidgets('a failing sound does not break the intro', (tester) async {
    final sound = FakeSound(failing: true);
    await tester.pumpWidget(host(sound));
    await tester.pump(const Duration(milliseconds: 300));
    await tester.pump(const Duration(milliseconds: 6000));
    await tester.pump(const Duration(milliseconds: 500));
    await tester.pump(const Duration(milliseconds: 100));
    expect(tester.takeException(), isNull);
    expect(find.byType(BalerionIntro), findsNothing);
    expect(sound.disposes, 1);
  });

  for (final brightness in Brightness.values) {
    testWidgets('after the intro the system bars match the $brightness theme', (
      tester,
    ) async {
      final theme = ThemeData(brightness: brightness);
      await tester.pumpWidget(Theme(data: theme, child: host(FakeSound())));
      await tester.pump(const Duration(milliseconds: 300));
      await tester.pump(const Duration(milliseconds: 6000));
      await tester.pump(const Duration(milliseconds: 500));
      await tester.pump(const Duration(milliseconds: 100));
      expect(find.byType(BalerionIntro), findsNothing);
      final style = SystemChrome.latestStyle;
      expect(style, appSystemBarsFor(theme));
      final light = brightness == Brightness.light;
      expect(
        style?.statusBarIconBrightness,
        light ? Brightness.dark : Brightness.light,
      );
      expect(style?.systemNavigationBarColor, theme.scaffoldBackgroundColor);
    });
  }
}
