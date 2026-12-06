import 'package:flutter/services.dart';
import 'package:material_ui/material_ui.dart';

import 'app/app_theme.dart';
import 'app/pendulum_session.dart';
import 'ui/home_page.dart';
import 'ui/intro/balerion_intro.dart';

Future<void> main() async {
  WidgetsFlutterBinding.ensureInitialized();
  // Portrait and both landscape sides (no upside-down); tilt reads its axis from the orientation.
  await SystemChrome.setPreferredOrientations([
    DeviceOrientation.portraitUp,
    DeviceOrientation.landscapeLeft,
    DeviceOrientation.landscapeRight,
  ]);
  runApp(const PendulumApp());
}

class PendulumApp extends StatefulWidget {
  const PendulumApp({
    super.key,
    this.sessionFactory,
    this.showIntro = true,
    this.themeController,
  });

  /// Lets tests supply a session with fake links.
  final PendulumSession Function()? sessionFactory;

  /// Plays the launch intro over the home page. Tests turn it off.
  final bool showIntro;

  /// Light or dark; tests pass one that does not touch storage.
  final ThemeController? themeController;

  @override
  State<PendulumApp> createState() => _PendulumAppState();
}

class _PendulumAppState extends State<PendulumApp> {
  late final PendulumSession _session;
  late final ThemeController _theme;

  @override
  void initState() {
    super.initState();
    _session = widget.sessionFactory?.call() ?? PendulumSession();
    _session.start();
    _theme = widget.themeController ?? (ThemeController()..load());
  }

  @override
  void dispose() {
    _session.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return ThemeScope(
      controller: _theme,
      child: ListenableBuilder(
        listenable: _theme,
        builder: (context, _) => MaterialApp(
          title: 'Inverted Pendulum',
          theme: lightTheme(),
          darkTheme: darkTheme(),
          themeMode: _theme.mode,
          builder: (context, child) {
            // The system bars follow the theme in both orientations (landscape has no AppBar
            // to set them), also after a theme switch once the intro is gone.
            final app = AnnotatedRegion<SystemUiOverlayStyle>(
              value: appSystemBarsFor(Theme.of(context)),
              child: child!,
            );
            return widget.showIntro ? BalerionIntroOverlay(child: app) : app;
          },
          home: HomePage(session: _session),
        ),
      ),
    );
  }
}
