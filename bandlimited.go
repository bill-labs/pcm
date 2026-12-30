package pcm

import (
	"sync"

	sn "go.one-one.info/sn-go"
)

const (
	dacFilterFrames = 40
	dacFilterTaps   = BandlimitedDACTaps
	dacFilterPhases = 2048
	dacFilterUnit   = 1 << 24
	dacFilterRing   = 64

	// BandlimitedDACScale converts filtered samples to the ordinary DAC
	// units. The filter can overshoot the DAC rails; halving the scale
	// leaves room for that ringing in the signed-16 transport.
	BandlimitedDACScale = 2
	// BandlimitedDACDelay is the fixed linear-phase delay in output frames.
	BandlimitedDACDelay = dacFilterFrames / 2
	// BandlimitedDACTaps bounds the duration of a transition in output frames.
	BandlimitedDACTaps = dacFilterFrames + 2
)

type dacStepKernels [dacFilterPhases + 1][dacFilterTaps]int32

var sharedDACStepKernels = sync.OnceValue(makeDACStepKernels)

// Integrate a continuous, Blackman-windowed low-pass impulse response on a
// fractional-frame grid. Differences of its step response give the change
// between successive output sample centers for a transition at any phase.
// Each quantized phase sums to exactly one, so repeated edges cannot drift.
func makeDACStepKernels() *dacStepKernels {
	const cutoff = 0.42 // cycles per output frame
	const points = dacFilterFrames * dacFilterPhases
	integral := make([]float64, points+1)
	var previous float64
	for i := range integral {
		x := float64(i)/dacFilterPhases - BandlimitedDACDelay
		weight := 2 * cutoff
		if x != 0 {
			weight = sn.FloatSin(2*sn.Pi*cutoff*x) / (sn.Pi * x)
		}
		window := 0.42 + 0.5*sn.FloatCos(2*sn.Pi*x/dacFilterFrames) +
			0.08*sn.FloatCos(4*sn.Pi*x/dacFilterFrames)
		weight *= window
		if i != 0 {
			integral[i] = integral[i-1] + (previous+weight)*0.5
		}
		previous = weight
	}

	kernels := new(dacStepKernels)
	total := integral[points]
	for phase := range kernels {
		var previous int32
		for tap := range kernels[phase] {
			// Evaluate at the center of the output frame. The kernel is
			// causal; a late edge leaves the first frame unchanged.
			position := tap*dacFilterPhases + dacFilterPhases/2 - phase
			position = min(max(position, 0), points)
			level := int32(sn.FloatRound(integral[position] * dacFilterUnit / total))
			kernels[phase][tap] = level - previous
			previous = level
		}
	}
	return kernels
}

// BandlimitedDAC reconstructs a piecewise constant DAC signal. Filtering its transitions directly
// avoids stepping through a high-rate intermediate sample stream. The ring
// holds future changes to the filtered level, rather than absolute levels.
type BandlimitedDAC struct {
	generator *Generator
	units     uint64
	divisor   int64
	phase     uint64
	timestamp uint64
	kernels   *dacStepKernels
	changes   [dacFilterRing + dacFilterTaps - 1]int64
	head      int
	tail      int
	target    int32
	level     int64
}

// NewBandlimitedDAC starts a reconstruction at time zero with a silent
// filter. unitsPerFrame sets the rational time grid used by Advance.
// A scale of 2 leaves headroom for ringing in full-range bipolar signals;
// a scale of 1 is suitable for DACs that already have transport headroom.
func NewBandlimitedDAC(generator *Generator, unitsPerFrame uint64, scale int) *BandlimitedDAC {
	if generator == nil || unitsPerFrame == 0 || unitsPerFrame > sn.MaxUint64/(dacFilterPhases+1) || (scale != 1 && scale != BandlimitedDACScale) {
		panic("invalid band-limited DAC configuration")
	}
	return &BandlimitedDAC{
		generator: generator,
		units:     unitsPerFrame,
		divisor:   int64(scale) * dacFilterUnit,
		kernels:   sharedDACStepKernels(),
		timestamp: generator.genTS,
	}
}

func (d *BandlimitedDAC) transition(sample int32) {
	delta := int64(sample - d.target)
	if delta == 0 {
		return
	}
	d.target = sample
	index := (d.phase*dacFilterPhases + d.units/2) / d.units
	kernel := &d.kernels[index]
	// A short spill area makes every kernel addition contiguous. Fold it
	// into the next ring revolution only when emitting the last frame.
	window := (*[dacFilterTaps]int64)(d.changes[d.head:])
	for i, weight := range kernel {
		window[i] += delta * int64(weight)
	}
	d.tail = dacFilterTaps
}

// Advance holds sample for elapsed rational time units and writes all
// complete frames to the generator. It returns the producer timestamp and
// the residual phase in unitsPerFrame. Chunk boundaries do not change output.
func (d *BandlimitedDAC) Advance(sample int16, elapsed uint64) (timestamp, phase uint64) {
	if elapsed == 0 {
		return d.timestamp, d.phase
	}
	d.transition(int32(sample))
	// Most DAC edges are shorter than one output frame. In this case
	// only the fractional phase and transition history need updating.
	var produced uint64
	if elapsed > sn.MaxUint64-d.phase {
		produced = elapsed / d.units
		elapsed %= d.units
	}
	counter := d.phase + elapsed
	if counter < d.units && produced == 0 {
		d.phase = counter
		return d.timestamp, d.phase
	}
	produced += counter / d.units
	d.phase = counter % d.units

	// Even a silent DAC can have an audible filter tail. Once that tail
	// settles, reuse the bulk silence path and exact PCM timestamps.
	active := min(produced, uint64(d.tail))
	for range active {
		d.level += d.changes[d.head]
		d.changes[d.head] = 0
		d.head++
		if d.head == dacFilterRing {
			copy(d.changes[:dacFilterTaps-1], d.changes[dacFilterRing:])
			clear(d.changes[dacFilterRing:])
			d.head = 0
		}
		d.timestamp++
		d.generator.AddSample(d.timestamp, clampS16(d.level/d.divisor))
	}
	d.tail -= int(active)
	remaining := produced - active
	if remaining == 0 {
		return d.timestamp, d.phase
	}
	level := int16(int64(d.target) * dacFilterUnit / d.divisor)
	if level == 0 {
		d.timestamp += remaining
		d.generator.AddSample(d.timestamp, 0)
		return d.timestamp, d.phase
	}
	for range remaining {
		d.timestamp++
		d.generator.AddSample(d.timestamp, level)
	}
	return d.timestamp, d.phase
}
