// Package audio contains the deterministic, host-independent PCM graph used by
// the emulated sound devices. The Ebitengine adapter is deliberately outside
// this package: everything here runs on the machine thread and uses emulated
// timestamps only.
package pcm

const (
	MaxChannels = 8
	VolumeUnity = 256
)

// Channel identifies a position in an interleaved PCM frame.
type Channel uint8

const (
	ChannelUnused Channel = iota
	ChannelMono
	ChannelFrontLeft
	ChannelFrontRight
	ChannelFrontCenter
	ChannelLFE
	ChannelRearLeft
	ChannelRearRight
	ChannelRearCenter
	ChannelSideLeft
	ChannelSideRight
)

// Source is one pull node in the native signed-16 PCM graph. Count is measured
// in frames, not components. Implementations fill caller-owned buffers and do
// not allocate while producing sound.
type Source interface {
	Rate() uint32
	Layout() []Channel
	Timestamp() uint64
	EOF() bool
	Available(count int) int
	Receive(dst []int16, count int) int
}

// MulDiv64 scales value by numerator/denominator without multiplying value as
// a whole first. It is exact when the two intermediate products fit uint64.
func MulDiv64(value, numerator, denominator uint64) uint64 {
	if denominator == 0 {
		return 0
	}
	return value/denominator*numerator + value%denominator*numerator/denominator
}

type sourceMeta struct {
	rate      uint32
	layout    [MaxChannels]Channel
	channels  int
	timestamp uint64
	eof       bool
}

func (m *sourceMeta) Rate() uint32      { return m.rate }
func (m *sourceMeta) Layout() []Channel { return m.layout[:m.channels] }
func (m *sourceMeta) Timestamp() uint64 { return m.timestamp }
func (m *sourceMeta) EOF() bool         { return m.eof }
func (m *sourceMeta) channelCount() int { return m.channels }
func sameLayout(a, b []Channel) bool {
	if len(a) != len(b) {
		return false
	}
	for i := range a {
		if a[i] != b[i] {
			return false
		}
	}
	return true
}

// Generator is the bounded mono ring fed by a live emulated producer. Its
// timestamp has exactly one writer: AddSample. Starvation never fabricates
// silence or advances the producer clock.
type Generator struct {
	sourceMeta
	buffer []int16
	genTS  uint64
	head   int
	length int
}

func NewGenerator(rate uint32, capacity int) *Generator {
	if rate == 0 || capacity <= 0 {
		return nil
	}
	g := &Generator{buffer: make([]int16, capacity)}
	g.rate, g.channels, g.layout[0] = rate, 1, ChannelMono
	return g
}

func (g *Generator) Available(_ int) int { return g.length }

func (g *Generator) Receive(dst []int16, count int) int {
	if count > g.length {
		count = g.length
	}
	if count > len(dst) {
		count = len(dst)
	}
	for i := 0; i < count; i++ {
		dst[i] = g.buffer[g.head]
		g.head++
		if g.head == len(g.buffer) {
			g.head = 0
		}
	}
	g.length -= count
	g.timestamp += uint64(count)
	return count
}

// AddSample advances the producer clock to ts. Missing samples are silence and
// sample is placed at ts. If the producer outruns the consumer, oldest samples
// are discarded so latency remains bounded. False means time moved backwards.
func (g *Generator) AddSample(ts uint64, sample int16) bool {
	if ts < g.genTS {
		return false
	}
	delta := ts - g.genTS
	capacity := len(g.buffer)
	count := delta
	if count > uint64(capacity) {
		count = uint64(capacity)
	}

	clen := g.length
	// Work with the true elapsed count for overflow detection. A very long gap
	// replaces the entire ring with its trailing silence and final sample.
	if delta >= uint64(capacity) {
		g.head, clen = 0, 0
		count = uint64(capacity)
	} else if uint64(clen)+delta > uint64(capacity) {
		over := int(uint64(clen) + delta - uint64(capacity))
		g.head = (g.head + over) % capacity
		clen -= over
		count = delta
	}

	endLen := clen + int(count)
	pos := (g.head + clen) % capacity
	for clen < endLen-1 {
		g.buffer[pos] = 0
		clen++
		pos++
		if pos == capacity {
			pos = 0
		}
	}
	if endLen > 0 {
		g.buffer[pos] = sample
	}
	g.genTS = ts
	g.length = endLen
	return true
}

type mixInput struct {
	source Source
	volume int32
}

// Mixer sums any number of already compatible sources. Sources must have the
// same rate and channel layout; format/rate/layout adapters belong before it.
type Mixer struct {
	sourceMeta
	capacity int
	head     int
	length   int
	buffer   []int64
	scratch  []int16
	inputs   []mixInput
}

func NewMixer(rate uint32, capacity int, layout []Channel) *Mixer {
	if rate == 0 || capacity <= 0 || len(layout) == 0 || len(layout) > MaxChannels {
		return nil
	}
	m := &Mixer{
		capacity: capacity,
		buffer:   make([]int64, capacity*len(layout)),
		scratch:  make([]int16, capacity*len(layout)),
	}
	m.rate, m.channels = rate, len(layout)
	copy(m.layout[:], layout)
	return m
}

func (m *Mixer) Add(source Source, volume int) bool {
	if source == nil || source.Rate() != m.rate || !sameLayout(source.Layout(), m.Layout()) {
		return false
	}
	if volume < 0 {
		volume = 0
	} else if volume > VolumeUnity {
		volume = VolumeUnity
	}
	m.inputs = append(m.inputs, mixInput{source: source, volume: int32(volume)})
	return true
}

func (m *Mixer) inputAvailable(count int) int {
	if count > m.capacity-m.length {
		count = m.capacity - m.length
	}
	live := 0
	for i := range m.inputs {
		input := &m.inputs[i]
		available := input.source.Available(count)
		if available == 0 {
			if input.source.EOF() {
				continue
			}
			return 0
		}
		live++
		if count > available {
			count = available
		}
	}
	if live == 0 {
		return 0
	}
	return count
}

func abs64(v int64) uint64 {
	if v < 0 {
		return uint64(-v)
	}
	return uint64(v)
}

func (m *Mixer) mixPartial(pos, count int) {
	channels := m.channels
	acc := m.buffer[pos*channels : (pos+count)*channels]
	clear(acc)
	var peak uint64
	for i := range m.inputs {
		input := &m.inputs[i]
		got := input.source.Receive(m.scratch, count)
		if input.volume == 0 {
			continue
		}
		for component := 0; component < got*channels; component++ {
			acc[component] += int64(m.scratch[component]) * int64(input.volume)
			if p := abs64(acc[component]); p > peak {
				peak = p
			}
		}
	}
	const fullScale = uint64(32767 * VolumeUnity)
	if peak > fullScale {
		for i := range acc {
			acc[i] = acc[i] * int64(fullScale) / int64(peak)
		}
	}
}

func (m *Mixer) mix(count int) {
	available := m.inputAvailable(count)
	for available > 0 {
		pos := m.head + m.length
		var contiguous int
		if pos < m.capacity {
			contiguous = m.capacity - pos
		} else {
			pos -= m.capacity
			contiguous = m.head - pos
		}
		if contiguous > available {
			contiguous = available
		}
		m.mixPartial(pos, contiguous)
		m.length += contiguous
		available -= contiguous
	}
}

func (m *Mixer) Available(count int) int {
	m.mix(count)
	if m.length < count && len(m.inputs) != 0 {
		m.eof = true
		for i := range m.inputs {
			if !m.inputs[i].source.EOF() {
				m.eof = false
				break
			}
		}
	}
	return m.length
}

func q8Round(v int64) int64 {
	if v >= 0 {
		return (v + 128) >> 8
	}
	return -((-v + 127) >> 8)
}

func clampS16(v int64) int16 {
	if v > 32767 {
		return 32767
	}
	if v < -32768 {
		return -32768
	}
	return int16(v)
}

func (m *Mixer) Receive(dst []int16, count int) int {
	if count > m.length {
		count = m.length
	}
	if max := len(dst) / m.channels; count > max {
		count = max
	}
	for frame := 0; frame < count; frame++ {
		acc := m.buffer[m.head*m.channels : (m.head+1)*m.channels]
		for channel := 0; channel < m.channels; channel++ {
			dst[frame*m.channels+channel] = clampS16(q8Round(acc[channel]))
		}
		m.head++
		if m.head == m.capacity {
			m.head = 0
		}
	}
	m.length -= count
	m.timestamp += uint64(count)
	return count
}

const matrixChunk = 256

// Matrix maps one channel layout to another through Q8 weights stored as
// weights[dst][src]. It is also the panning primitive used by the two AY chips.
type Matrix struct {
	sourceMeta
	child   Source
	weights [MaxChannels][MaxChannels]int16
	scratch [matrixChunk * MaxChannels]int16
}

func NewMatrix(child Source, layout []Channel, weights []int16) *Matrix {
	if child == nil || len(layout) == 0 || len(layout) > MaxChannels ||
		len(child.Layout()) > MaxChannels || len(weights) != len(layout)*len(child.Layout()) {
		return nil
	}
	m := &Matrix{child: child}
	m.rate, m.channels = child.Rate(), len(layout)
	copy(m.layout[:], layout)
	for dst := range layout {
		for src := range child.Layout() {
			m.weights[dst][src] = weights[dst*len(child.Layout())+src]
		}
	}
	return m
}

func NewStereoPan(child Source, left, right int16) *Matrix {
	return NewMatrix(child, []Channel{ChannelFrontLeft, ChannelFrontRight}, []int16{left, right})
}

func layoutHas(layout []Channel, channel Channel) bool {
	for _, candidate := range layout {
		if candidate == channel {
			return true
		}
	}
	return false
}

// remixWeight is the Microlib layout policy. Mono duplicates, downmixing to
// mono averages all positional channels, and channels absent from the target
// fold into their nearest fronts. LFE is deliberately never folded.
func remixWeight(dst, src Channel, sourceLayout, targetLayout []Channel) int16 {
	if dst == ChannelUnused || src == ChannelUnused {
		return 0
	}
	if dst == src {
		return VolumeUnity
	}
	if dst == ChannelLFE || src == ChannelLFE {
		return 0
	}
	if src == ChannelMono {
		return VolumeUnity
	}
	if dst == ChannelMono {
		positions := 0
		for _, channel := range sourceLayout {
			if channel != ChannelUnused && channel != ChannelLFE {
				positions++
			}
		}
		if positions != 0 {
			return int16(VolumeUnity / positions)
		}
		return 0
	}
	if layoutHas(targetLayout, src) {
		return 0
	}
	switch src {
	case ChannelFrontCenter:
		if dst == ChannelFrontLeft || dst == ChannelFrontRight {
			return 181
		}
	case ChannelRearLeft, ChannelSideLeft:
		if dst == ChannelFrontLeft {
			return 181
		}
	case ChannelRearRight, ChannelSideRight:
		if dst == ChannelFrontRight {
			return 181
		}
	case ChannelRearCenter:
		if dst == ChannelFrontLeft || dst == ChannelFrontRight {
			return 128
		}
	}
	return 0
}

// NewRemix builds an automatic channel-layout adapter. Identity and mere slot
// permutations intentionally still use a Matrix: it keeps the graph uniform
// and leaves bypass decisions to a future chain builder.
func NewRemix(child Source, layout []Channel) *Matrix {
	if child == nil || len(layout) == 0 || len(layout) > MaxChannels || len(child.Layout()) > MaxChannels {
		return nil
	}
	var weights [MaxChannels * MaxChannels]int16
	count := len(layout) * len(child.Layout())
	for dst, dstChannel := range layout {
		for src, srcChannel := range child.Layout() {
			weights[dst*len(child.Layout())+src] = remixWeight(
				dstChannel, srcChannel, child.Layout(), layout)
		}
	}
	return NewMatrix(child, layout, weights[:count])
}

func (m *Matrix) Available(count int) int {
	available := m.child.Available(count)
	if m.child.EOF() {
		m.eof = true
	}
	return available
}

func (m *Matrix) Receive(dst []int16, count int) int {
	srcChannels, dstChannels := len(m.child.Layout()), m.channels
	if max := len(dst) / dstChannels; count > max {
		count = max
	}
	total := 0
	for total < count {
		chunk := count - total
		if chunk > matrixChunk {
			chunk = matrixChunk
		}
		got := m.child.Receive(m.scratch[:], chunk)
		if got == 0 {
			if m.child.EOF() {
				m.eof = true
			}
			break
		}
		for frame := 0; frame < got; frame++ {
			for out := 0; out < dstChannels; out++ {
				var sum int64
				for in := 0; in < srcChannels; in++ {
					sum += int64(m.scratch[frame*srcChannels+in]) * int64(m.weights[out][in])
				}
				dst[(total+frame)*dstChannels+out] = clampS16(q8Round(sum))
			}
		}
		total += got
		if got < chunk {
			break
		}
	}
	m.timestamp += uint64(total)
	return total
}
