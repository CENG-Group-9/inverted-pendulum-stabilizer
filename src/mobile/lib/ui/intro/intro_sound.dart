import 'package:audioplayers/audioplayers.dart';
import 'package:flutter/foundation.dart';

import 'intro_particles.dart';

/// One sound effect of the intro: [asset] under assets/audio/, started at [at] seconds on the
/// intro clock, at [volume].
class IntroCue {
  const IntroCue(this.asset, this.at, this.volume);
  final String asset;
  final double at;
  final double volume;
}

/// The site's cue list (intro.js CUES), tied to this port's timeline constants.
const List<IntroCue> kIntroCues = [
  IntroCue('ambience', 0, 0.55),
  IntroCue('wing', kPass0, 0.9),
  IntroCue('roar', 1.5, 0.4),
  IntroCue('breath', kFire0, 0.8),
  IntroCue('ignite', kIgnite + 0.05, 0.45),
  IntroCue('impact', kSlam - 0.02, 0.9),
  IntroCue('wildfire', kWild - 0.05, 0.8),
];

/// Sound for the launch intro. The intro drives it from its own ticker clock: [start] once,
/// [update] every frame with the intro time, [fadeTo] while the intro fades out, [dispose] at the end.
/// An implementation must never throw and must never block the intro.
abstract class IntroSound {
  /// Preloads the cues; returns at once.
  void start();

  /// Plays every cue whose start time has been reached (each exactly once).
  void update(double seconds);

  /// Scales all playing sound by [gain] (1 = full, 0 = silent).
  void fadeTo(double gain);

  /// Stops and releases every player.
  void dispose();
}

/// No sound at all (disableAnimations, tests).
class SilentIntroSound implements IntroSound {
  const SilentIntroSound();
  @override
  void start() {}
  @override
  void update(double seconds) {}
  @override
  void fadeTo(double gain) {}
  @override
  void dispose() {}
}

/// The audioplayers backend: one low-latency player per cue so cues overlap. Any failure
/// (missing file, no audio device, web autoplay block) is swallowed and the intro stays silent.
class AudioplayersIntroSound implements IntroSound {
  AudioplayersIntroSound({this.cues = kIntroCues});

  final List<IntroCue> cues;
  final List<_CuePlayer> _players = [];
  bool _disposed = false;
  double _gain = 1;

  @override
  void start() {
    for (final cue in cues) {
      try {
        final p = _CuePlayer(cue);
        _players.add(p);
        p.load();
      } catch (e) {
        debugPrint('IntroSound: ${cue.asset} not loaded: $e');
      }
    }
  }

  @override
  void update(double seconds) {
    if (_disposed) return;
    for (final p in _players) {
      if (!p.fired && seconds >= p.cue.at) p.play(_gain);
    }
  }

  @override
  void fadeTo(double gain) {
    if (_disposed) return;
    _gain = gain < 0 ? 0 : (gain > 1 ? 1 : gain);
    for (final p in _players) {
      p.setGain(_gain);
    }
  }

  @override
  void dispose() {
    if (_disposed) return;
    _disposed = true;
    for (final p in _players) {
      p.dispose();
    }
    _players.clear();
  }
}

class _CuePlayer {
  _CuePlayer(this.cue) : _player = AudioPlayer();

  final IntroCue cue;
  final AudioPlayer _player;
  bool fired = false;
  bool _ready = false;
  bool _wantPlay = false;
  bool _disposed = false;
  double _gain = 1;

  // Never lets a failure escape: audio errors are not the intro's business.
  Future<void> _guard(Future<void> Function() f) async {
    try {
      await f();
    } catch (e) {
      debugPrint('IntroSound: ${cue.asset}: $e');
    }
  }

  void load() => _guard(() async {
    await _player.setPlayerMode(PlayerMode.lowLatency);
    // ambient: mixes with other apps and respects the silent switch
    await _player.setAudioContext(
      AudioContext(
        iOS: AudioContextIOS(category: AVAudioSessionCategory.ambient),
        android: const AudioContextAndroid(
          audioFocus: AndroidAudioFocus.none,
          usageType: AndroidUsageType.game,
          contentType: AndroidContentType.sonification,
        ),
      ),
    );
    await _player.setReleaseMode(ReleaseMode.release);
    await _player.setSource(AssetSource('audio/${cue.asset}.mp3'));
    _ready = true;
    if (_wantPlay && !_disposed) await _resume();
  });

  Future<void> _resume() async {
    await _player.setVolume(cue.volume * _gain);
    await _player.resume();
  }

  void play(double gain) {
    fired = true;
    _gain = gain;
    if (_disposed) return;
    if (_ready) {
      _guard(_resume);
    } else {
      _wantPlay = true; // plays as soon as loading finishes (late join)
    }
  }

  void setGain(double gain) {
    _gain = gain;
    if (_ready && !_disposed) _guard(() => _player.setVolume(cue.volume * gain));
  }

  void dispose() {
    _disposed = true;
    _guard(() async {
      await _player.stop();
      await _player.dispose();
    });
  }
}
