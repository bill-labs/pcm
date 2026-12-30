package pcm

import sn "go.one-one.info/sn-go"

// LevelSignal converts timestamped constant-level edges into a bounded mono
// PCM source. Each output sample is the exact integer average of its source
// clock interval; no host clock or device is involved.
type LevelSignal struct {
	generator *Generator
	sourceHz  uint64
	rate      uint64
	lastTick  uint64
	phase     uint64
	area      int64
	level     int16
	index     uint64
}

// NewLevelSignal returns nil for a rate, capacity or source clock that cannot
// be represented safely by the integer area accumulator.
func NewLevelSignal(rate uint32, capacity int, sourceHz uint64) *LevelSignal {
	if rate == 0 || capacity <= 0 || sourceHz == 0 || sourceHz > sn.MaxInt64/32768 {
		return nil
	}
	return &LevelSignal{
		generator: NewGenerator(rate, capacity), sourceHz: sourceHz, rate: uint64(rate),
	}
}

// Source is the live mono generator to connect to a PCM graph.
func (signal *LevelSignal) Source() Source {
	if signal == nil {
		return nil
	}
	return signal.generator
}

// SetLevel integrates the previous level through tick, then selects the new
// level. A backwards tick is rejected without changing state.
func (signal *LevelSignal) SetLevel(level int16, tick uint64) bool {
	if !signal.Advance(tick) {
		return false
	}
	signal.level = level
	return true
}

// Advance integrates a stable level through tick and publishes all completed
// sample intervals. Missing sample positions are never filled by the generator.
func (signal *LevelSignal) Advance(tick uint64) bool {
	if signal == nil || tick < signal.lastTick {
		return false
	}
	for tick > signal.lastTick {
		spanTicks := min(tick-signal.lastTick, sn.MaxUint64/signal.rate)
		remaining := spanTicks * signal.rate
		for remaining != 0 {
			span := min(remaining, signal.sourceHz-signal.phase)
			signal.area += int64(signal.level) * int64(span)
			signal.phase += span
			remaining -= span
			if signal.phase == signal.sourceHz {
				signal.index++
				signal.generator.AddSample(signal.index, int16(signal.area/int64(signal.sourceHz)))
				signal.phase, signal.area = 0, 0
			}
		}
		signal.lastTick += spanTicks
	}
	return true
}
