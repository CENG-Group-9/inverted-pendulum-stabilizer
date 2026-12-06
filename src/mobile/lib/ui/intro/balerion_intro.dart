import 'package:flutter/scheduler.dart';
import 'package:flutter/services.dart';
import 'package:flutter/widgets.dart';
import 'package:material_ui/material_ui.dart' show Theme, ThemeData;

import 'intro_painter.dart';
import 'intro_particles.dart';
import 'intro_scene.dart';
import 'intro_sound.dart';

/// Shows the Balerion intro over [child] (the app) on every start. The app builds underneath;
/// when the intro ends it fades out and is removed from the tree.
/// With system animations disabled the intro is skipped entirely, sound included.
class BalerionIntroOverlay extends StatefulWidget {
  const BalerionIntroOverlay({
    super.key,
    required this.child,
    this.soundFactory,
  });

  final Widget child;

  /// Builds the intro's sound; tests pass a fake. Default: the audioplayers backend.
  final IntroSound Function()? soundFactory;

  @override
  State<BalerionIntroOverlay> createState() => _BalerionIntroOverlayState();
}

class _BalerionIntroOverlayState extends State<BalerionIntroOverlay> {
  bool _active = true;
  bool _checked = false;

  @override
  void didChangeDependencies() {
    super.didChangeDependencies();
    if (!_checked) {
      _checked = true;
      if (MediaQuery.of(context).disableAnimations) _active = false;
    }
  }

  @override
  Widget build(BuildContext context) {
    return Stack(
      fit: StackFit.expand,
      children: [
        widget.child,
        if (_active)
          BalerionIntro(
            onFinished: () => setState(() => _active = false),
            soundFactory: widget.soundFactory,
          ),
      ],
    );
  }
}

/// System bar style of the app itself for [theme]: dark icons on the light background in the
/// light theme, light icons on the dark background in the dark theme.
SystemUiOverlayStyle appSystemBarsFor(ThemeData theme) {
  final light = theme.brightness == Brightness.light;
  return SystemUiOverlayStyle(
    statusBarColor: const Color(0x00000000),
    statusBarIconBrightness: light ? Brightness.dark : Brightness.light,
    statusBarBrightness: light ? Brightness.light : Brightness.dark,
    systemNavigationBarColor: theme.scaffoldBackgroundColor,
    systemNavigationBarIconBrightness: light
        ? Brightness.dark
        : Brightness.light,
  );
}

/// The intro itself: a Ticker advances [IntroScene], which is the repaint Listenable of
/// [IntroPainter]; no setState per frame.
class BalerionIntro extends StatefulWidget {
  const BalerionIntro({super.key, required this.onFinished, this.soundFactory});

  /// Called once the fade-out has completed.
  final VoidCallback onFinished;

  /// Builds the sound service; null means the real one.
  final IntroSound Function()? soundFactory;

  @override
  State<BalerionIntro> createState() => _BalerionIntroState();
}

class _BalerionIntroState extends State<BalerionIntro>
    with SingleTickerProviderStateMixin, WidgetsBindingObserver {
  static const double _fadeSeconds = 0.4;
  static const SystemUiOverlayStyle _bars = SystemUiOverlayStyle(
    statusBarColor: Color(0x00000000),
    statusBarIconBrightness: Brightness.light,
    statusBarBrightness: Brightness.dark,
    systemNavigationBarColor: kIntroBackground,
    systemNavigationBarIconBrightness: Brightness.light,
  );

  final IntroScene _scene = IntroScene();
  late final IntroPainter _painter = IntroPainter(_scene);
  Ticker? _ticker;
  double _now = 0;
  double _fadeStart = -1;
  bool _fading = false;
  bool _finished = false;

  // The app's bars, put back when the intro goes: without an AppBar (landscape) nothing else
  // would replace the intro's light-on-black bars, which break the light theme.
  SystemUiOverlayStyle _appBars = SystemUiOverlayStyle.dark;

  // Sound cues (kIntroCues) are played on this clock, from _onTick.
  IntroSound? _sound;
  bool _soundDone = false;

  @override
  void initState() {
    super.initState();
    WidgetsBinding.instance.addObserver(this);
    _safeSound(() {
      _sound = (widget.soundFactory ?? AudioplayersIntroSound.new)();
      _sound!.start();
    });
  }

  /// Sound must never break or block the intro.
  void _safeSound(void Function() f) {
    if (_soundDone) return;
    try {
      f();
    } catch (e) {
      debugPrint('Intro sound failed: $e');
    }
  }

  void _endSound() {
    if (_soundDone) return;
    _safeSound(() => _sound?.dispose());
    _soundDone = true;
  }

  @override
  void didChangeAppLifecycleState(AppLifecycleState state) {
    if (state == AppLifecycleState.paused ||
        state == AppLifecycleState.hidden) {
      // No frames run in the background, so the fade could not play: cut the sound now.
      _endSound();
      _skip();
    }
  }

  void _onTick(Duration elapsed) {
    _now = elapsed.inMicroseconds / Duration.microsecondsPerSecond;
    if (_fadeStart < 0) {
      _scene.step(_now);
      _safeSound(() => _sound?.update(_now));
      if (_now > kEnd) _skip();
    } else {
      final p = (_now - _fadeStart) / _fadeSeconds;
      if (p >= 1) {
        _endSound();
        _scene.setFade(0);
        _ticker?.stop();
        if (!_finished) {
          _finished = true;
          widget.onFinished();
        }
      } else {
        _scene.setFade(1 - p);
        _safeSound(() => _sound?.fadeTo(1 - p));
      }
    }
  }

  /// Ends the intro (at the end of the timeline, or when the app is sent to the background).
  void _skip() {
    if (_fading || !mounted) return;
    setState(() => _fading = true);
    _fadeStart = _now;
  }

  @override
  void didChangeDependencies() {
    super.didChangeDependencies();
    _appBars = appSystemBarsFor(Theme.of(context));
  }

  @override
  void dispose() {
    SystemChrome.setSystemUIOverlayStyle(_appBars);
    WidgetsBinding.instance.removeObserver(this);
    _endSound();
    _ticker?.dispose();
    _scene.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return AnnotatedRegion<SystemUiOverlayStyle>(
      value: _bars,
      // nothing skips the intro: it blocks touches to the app underneath until it has faded out
      child: AbsorbPointer(
        absorbing: !_fading,
        child: LayoutBuilder(
          // The scene is configured (art painted once) before the clock starts, so the first
          // frame already shows the night sky: nothing flashes before it.
          builder: (context, constraints) {
            _scene.configure(constraints.biggest);
            _ticker ??= createTicker(_onTick)..start();
            return RepaintBoundary(
              child: CustomPaint(painter: _painter, size: Size.infinite),
            );
          },
        ),
      ),
    );
  }
}
