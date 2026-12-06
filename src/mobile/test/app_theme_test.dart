import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pendulum_mobile_app/app/app_theme.dart';
import 'package:pendulum_mobile_app/app/pendulum_session.dart';
import 'package:pendulum_mobile_app/main.dart';
import 'package:pendulum_mobile_app/ui/intro/balerion_intro.dart';

void main() {
  testWidgets(
    'starts dark like the site and the button switches to light and back',
    (tester) async {
      final theme = ThemeController(persist: false);
      await tester.pumpWidget(
        PendulumApp(
          showIntro: false,
          themeController: theme,
          sessionFactory: () => PendulumSession(useAccelerometer: false),
        ),
      );
      await tester.pump(const Duration(milliseconds: 200));

      expect(theme.isDark, isTrue);
      expect(
        BalerionColors.of(tester.element(find.byType(Scaffold))).neon,
        isTrue,
      );

      await tester.tap(find.byKey(const ValueKey('theme-toggle')));
      await tester.pumpAndSettle(const Duration(milliseconds: 100));
      expect(theme.isDark, isFalse);
      expect(
        BalerionColors.of(tester.element(find.byType(Scaffold))).neon,
        isFalse,
      );

      await tester.tap(find.byKey(const ValueKey('theme-toggle')));
      await tester.pumpAndSettle(const Duration(milliseconds: 100));
      expect(theme.isDark, isTrue);
    },
  );

  testWidgets('in landscape the system bars follow a theme switch', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(812, 375));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final theme = ThemeController(persist: false);
    await tester.pumpWidget(
      PendulumApp(
        showIntro: false,
        themeController: theme,
        sessionFactory: () => PendulumSession(useAccelerometer: false),
      ),
    );
    await tester.pump(const Duration(milliseconds: 200));
    // Landscape has no AppBar: the bars come from the app itself.
    expect(find.byType(AppBar), findsNothing);
    expect(SystemChrome.latestStyle, appSystemBarsFor(darkTheme()));

    await tester.tap(find.byKey(const ValueKey('theme-toggle')));
    await tester.pumpAndSettle(const Duration(milliseconds: 100));
    expect(theme.isDark, isFalse);
    final light = SystemChrome.latestStyle;
    expect(light, appSystemBarsFor(lightTheme()));
    expect(light?.statusBarIconBrightness, Brightness.dark);
    expect(light?.systemNavigationBarIconBrightness, Brightness.dark);
  });

  test('both themes use the site fonts', () {
    for (final theme in [lightTheme(), darkTheme()]) {
      expect(theme.textTheme.bodyMedium?.fontFamily, bodyFont);
      expect(theme.textTheme.titleLarge?.fontFamily, displayFont);
    }
  });
}
