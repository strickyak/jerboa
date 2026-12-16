# Jerboa-1616-Four Demo Patch Ideas

## Patch & `./fritz` Diagram Notation

- **Flow shorthand**: `MOD_A => ( F->A, L->B ) => MOD_B` patches output pins (`F`, `L`, ...) of the upstream module into input pins (`A`, `B`, `C`, ...) of the downstream module; `(C <- +5)` ties input `C` to `+5 V` (engaging the `C > 2.5 V` `-1.00 octave` sub-octave shift); `*` marks which internal stage a `COMBO` slot's Knob `K` controls.
- **Generating Fritzing diagrams (`./fritz`)**:
  ```bash
  ./fritz -spec '{
    title = "Demo 1: Triple-LFO Generative Sub-Bass Sine Voice";
    D = "Display (5-Mode)";
    X = "COMBO LFO:T+T*+S";
    Y = "COMBO SIN+E*+VCA";
    C(Y) = +5V;
    F(X) = A(Y);
    L(X) = B(Y);
    F(Y) = A(scope-in) = L(audio-in) = R(audio-in);
  }' -out doc/demo1-sub-bass.png
  ```

---

## Demos

### 1. Triple-LFO Generative Sub-Bass Sine Voice (`COMBO` + `COMBO`)

```text
LFO:T+T*+S => ( F->A, L->B ) => SIN+E*+VCA (C <- +5) => F->audio_in
```

```text
{
  title = "Demo 1: Triple-LFO Generative Sub-Bass Sine Voice";
  D = "Display (5-Mode)";
  X = "COMBO LFO:T+T*+S";
  Y = "COMBO SIN+E*+VCA";
  C(Y) = +5V;
  F(X) = A(Y);
  L(X) = B(Y);
  F(Y) = A(scope-in) = L(audio-in) = R(audio-in);
}
```

- **Slot `X` — `COMBO · LFO:T+T*+S` (`ryg`)**: Triple chained FM LFO (`lfo_tri -> lfo_tri* -> lfo_sin`). `F` emits an evolving organic pitch contour into `A(Y)`, while `L` emits the final LFO's square gate into `B(Y)`; Knob `K` varies the middle LFO rate to morph the rhythm and melody phrasing.
- **Slot `Y` — `COMBO · SIN+E*+VCA` (`y`)**: Tying `C(Y) = +5V` drops the Sine VCO down one octave (`27.5 Hz .. 556 Hz`); `B(Y)` triggers `ADSR*` (speed set by Knob `K`) into `VCA2`, sending shaped sub-bass notes from `F(Y)` to `SCOPE IN` (`A`) and stereo `AUDIO IN` (`L4`, `R4`).

![Demo 1 Fritzing Wiring Diagram](demo1-sub-bass.png)
