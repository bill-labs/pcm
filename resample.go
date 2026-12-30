package pcm

// Resampler is Microlib's deterministic integer box resampler. Downsampling
// averages the source frames covered by each destination frame; upsampling is
// sample-and-hold. A higher-quality implementation can satisfy the same Source
// contract later without changing mixers or devices.
type Resampler struct {
	sourceMeta
	child      Source
	quotient   uint32
	modulus    uint32
	divisor    uint32
	remainder  uint32
	up         bool
	group      []int16
	hold       [MaxChannels]int16
	holdRemain uint32
}

func NewResampler(child Source, rate uint32) Source {
	if child == nil || rate == 0 || len(child.Layout()) > MaxChannels {
		return nil
	}
	if child.Rate() == rate {
		return child
	}
	r := &Resampler{child: child}
	r.rate, r.channels = rate, len(child.Layout())
	copy(r.layout[:], child.Layout())
	if child.Rate() > rate {
		r.quotient = child.Rate() / rate
		r.modulus = child.Rate() % rate
		r.divisor = rate
		r.group = make([]int16, int(r.quotient+1)*r.channels)
	} else {
		r.up = true
		r.quotient = rate / child.Rate()
		r.modulus = rate % child.Rate()
		r.divisor = child.Rate()
	}
	return r
}

func (r *Resampler) Available(count int) int {
	need := int(MulDiv64(uint64(count), uint64(r.child.Rate()), uint64(r.rate)) + 1)
	got := r.child.Available(need)
	available := int(MulDiv64(uint64(got), uint64(r.rate), uint64(r.child.Rate())))
	if r.up {
		available += int(r.holdRemain)
	}
	if r.child.EOF() {
		r.eof = true
		if available == 0 && (got != 0 || r.up && r.holdRemain != 0) {
			available = 1
		}
	}
	if available > count {
		available = count
	}
	return available
}

func (r *Resampler) Receive(dst []int16, count int) int {
	if max := len(dst) / r.channels; count > max {
		count = max
	}
	if r.up {
		return r.receiveUp(dst, count)
	}
	return r.receiveDown(dst, count)
}

func (r *Resampler) receiveDown(dst []int16, count int) int {
	produced := 0
	for produced < count {
		groupFrames := r.quotient
		newRemainder := r.remainder + r.modulus
		if newRemainder >= r.divisor {
			groupFrames++
			newRemainder -= r.divisor
		}
		available := r.child.Available(int(groupFrames))
		if available < int(groupFrames) && !r.child.EOF() {
			break
		}
		if available == 0 {
			if r.child.EOF() {
				r.eof = true
			}
			break
		}
		if available > int(groupFrames) {
			available = int(groupFrames)
		}
		got := r.child.Receive(r.group, available)
		if got == 0 {
			if r.child.EOF() {
				r.eof = true
			}
			break
		}
		for channel := 0; channel < r.channels; channel++ {
			var sum int64
			for frame := 0; frame < got; frame++ {
				sum += int64(r.group[frame*r.channels+channel])
			}
			average := sum / int64(got)
			mod := sum % int64(got)
			if mod >= 0 {
				if 2*mod >= int64(got) {
					average++
				}
			} else if -2*mod > int64(got) {
				average--
			}
			dst[produced*r.channels+channel] = int16(average)
		}
		produced++
		r.remainder = newRemainder
		if got < int(groupFrames) {
			if r.child.EOF() {
				r.eof = true
			}
			break
		}
	}
	r.timestamp += uint64(produced)
	return produced
}

func (r *Resampler) receiveUp(dst []int16, count int) int {
	produced := 0
	for produced < count {
		if r.holdRemain == 0 {
			if r.child.Available(1) < 1 || r.child.Receive(r.hold[:r.channels], 1) < 1 {
				if r.child.EOF() {
					r.eof = true
				}
				break
			}
			r.holdRemain = r.quotient
			r.remainder += r.modulus
			if r.remainder >= r.divisor {
				r.holdRemain++
				r.remainder -= r.divisor
			}
		}
		emit := count - produced
		if emit > int(r.holdRemain) {
			emit = int(r.holdRemain)
		}
		r.holdRemain -= uint32(emit)
		for range emit {
			copy(dst[produced*r.channels:(produced+1)*r.channels], r.hold[:r.channels])
			produced++
		}
	}
	r.timestamp += uint64(produced)
	return produced
}
