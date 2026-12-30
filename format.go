package pcm

// Format is the external PCM wire format. Its values deliberately match
// Microlib's MAU_FORMAT_* protocol: the native graph itself always carries
// signed 16-bit samples, while format adapters live at its edges.
type Format uint16

const (
	formatFloat     Format = 0x0100
	formatULaw      Format = 0x0200
	formatALaw      Format = 0x0300
	formatBytes     Format = 0x0400
	formatBigEndian Format = 0x0040
	formatUnsigned  Format = 0x0080

	FormatS8    Format = 0x0000
	FormatU8    Format = formatUnsigned
	FormatS16LE Format = 0x0001
	FormatU16LE Format = formatUnsigned | 0x0001
	FormatS16BE Format = formatBigEndian | 0x0001
	FormatU16BE Format = formatUnsigned | formatBigEndian | 0x0001
	FormatS32LE Format = 0x0002
	FormatU32LE Format = formatUnsigned | 0x0002
	FormatS32BE Format = formatBigEndian | 0x0002
	FormatU32BE Format = formatUnsigned | formatBigEndian | 0x0002
	FormatS24LE Format = formatBytes | 0x0002
	FormatU24LE Format = formatBytes | formatUnsigned | 0x0002
	FormatS24BE Format = formatBytes | formatBigEndian | 0x0002
	FormatU24BE Format = formatBytes | formatUnsigned | formatBigEndian | 0x0002
	FormatF32LE Format = formatFloat | 0x0001
	FormatF32BE Format = formatFloat | formatBigEndian | 0x0001
	FormatF64LE Format = formatFloat | 0x0002
	FormatF64BE Format = formatFloat | formatBigEndian | 0x0002
	FormatULaw  Format = formatULaw
	FormatALaw  Format = formatALaw
)

func (f Format) SampleSize() int {
	switch f {
	case FormatS8, FormatU8, FormatULaw, FormatALaw:
		return 1
	case FormatS16LE, FormatU16LE, FormatS16BE, FormatU16BE:
		return 2
	case FormatS24LE, FormatU24LE, FormatS24BE, FormatU24BE:
		return 3
	case FormatS32LE, FormatU32LE, FormatS32BE, FormatU32BE,
		FormatF32LE, FormatF32BE:
		return 4
	case FormatF64LE, FormatF64BE:
		return 8
	default:
		return 0
	}
}

// Encode converts native s16 components into an external PCM representation.
// It returns the number of complete components written. Unsupported formats or
// a destination too small for one component return zero. It never allocates.
func Encode(format Format, dst []byte, src []int16) int {
	size := format.SampleSize()
	if size == 0 {
		return 0
	}
	count := len(dst) / size
	if count > len(src) {
		count = len(src)
	}
	for i := 0; i < count; i++ {
		out := dst[i*size : (i+1)*size]
		s := src[i]
		switch format {
		case FormatS8:
			out[0] = quantize8(s)
		case FormatU8:
			out[0] = quantize8(s) ^ 0x80
		case FormatS16LE, FormatU16LE:
			v := uint16(s)
			if format == FormatU16LE {
				v ^= 0x8000
			}
			out[0], out[1] = byte(v), byte(v>>8)
		case FormatS16BE, FormatU16BE:
			v := uint16(s)
			if format == FormatU16BE {
				v ^= 0x8000
			}
			out[0], out[1] = byte(v>>8), byte(v)
		case FormatS24LE, FormatU24LE:
			v := uint16(s)
			if format == FormatU24LE {
				v ^= 0x8000
			}
			out[0], out[1], out[2] = 0, byte(v), byte(v>>8)
		case FormatS24BE, FormatU24BE:
			v := uint16(s)
			if format == FormatU24BE {
				v ^= 0x8000
			}
			out[0], out[1], out[2] = byte(v>>8), byte(v), 0
		case FormatS32LE, FormatU32LE:
			v := uint16(s)
			if format == FormatU32LE {
				v ^= 0x8000
			}
			out[0], out[1], out[2], out[3] = 0, 0, byte(v), byte(v>>8)
		case FormatS32BE, FormatU32BE:
			v := uint16(s)
			if format == FormatU32BE {
				v ^= 0x8000
			}
			out[0], out[1], out[2], out[3] = byte(v>>8), byte(v), 0, 0
		case FormatULaw:
			out[0] = uLawByte(s)
		case FormatALaw:
			out[0] = aLawByte(s)
		case FormatF32LE, FormatF32BE:
			v := f32Bits(s)
			if format == FormatF32LE {
				putLE32(out, v)
			} else {
				putBE32(out, v)
			}
		case FormatF64LE, FormatF64BE:
			v := f64Bits(s)
			if format == FormatF64LE {
				putLE64(out, v)
			} else {
				putBE64(out, v)
			}
		}
	}
	return count
}

// Decode converts complete external PCM components to native s16. Like Encode,
// it processes the shorter buffer and never allocates.
func Decode(format Format, dst []int16, src []byte) int {
	size := format.SampleSize()
	if size == 0 {
		return 0
	}
	count := len(src) / size
	if count > len(dst) {
		count = len(dst)
	}
	for i := 0; i < count; i++ {
		in := src[i*size : (i+1)*size]
		var v uint16
		switch format {
		case FormatS8:
			dst[i] = int16(uint16(in[0]) << 8)
		case FormatU8:
			dst[i] = int16(uint16(in[0]^0x80) << 8)
		case FormatS16LE, FormatU16LE:
			v = uint16(in[0]) | uint16(in[1])<<8
			if format == FormatU16LE {
				v ^= 0x8000
			}
			dst[i] = int16(v)
		case FormatS16BE, FormatU16BE:
			v = uint16(in[0])<<8 | uint16(in[1])
			if format == FormatU16BE {
				v ^= 0x8000
			}
			dst[i] = int16(v)
		case FormatS24LE, FormatU24LE:
			v = uint16(in[1]) | uint16(in[2])<<8
			if format == FormatU24LE {
				v ^= 0x8000
			}
			dst[i] = int16(v)
		case FormatS24BE, FormatU24BE:
			v = uint16(in[0])<<8 | uint16(in[1])
			if format == FormatU24BE {
				v ^= 0x8000
			}
			dst[i] = int16(v)
		case FormatS32LE, FormatU32LE:
			v = uint16(in[2]) | uint16(in[3])<<8
			if format == FormatU32LE {
				v ^= 0x8000
			}
			dst[i] = int16(v)
		case FormatS32BE, FormatU32BE:
			v = uint16(in[0])<<8 | uint16(in[1])
			if format == FormatU32BE {
				v ^= 0x8000
			}
			dst[i] = int16(v)
		case FormatULaw:
			dst[i] = uLawSample(in[0])
		case FormatALaw:
			dst[i] = aLawSample(in[0])
		case FormatF32LE:
			dst[i] = f32Sample(getLE32(in))
		case FormatF32BE:
			dst[i] = f32Sample(getBE32(in))
		case FormatF64LE:
			dst[i] = f64Sample(getLE64(in))
		case FormatF64BE:
			dst[i] = f64Sample(getBE64(in))
		}
	}
	return count
}

func quantize8(s int16) byte {
	v := (int32(s) + 128) >> 8
	if v > 127 {
		v = 127
	}
	return byte(v)
}

func uLawByte(s int16) byte {
	m := int32(s) + 2
	var v, sign uint32
	if m >= 0 {
		v = uint32(m) >> 2
	} else {
		v = (uint32(-m) + 3) >> 2
		sign = 0x80
	}
	v += 33
	if v > 0x1fff {
		v = 0x1fff
	}
	exp := uint32(7)
	for exp > 0 && v&(0x20<<exp) == 0 {
		exp--
	}
	return byte(^(sign | exp<<4 | v>>(exp+1)&0x0f))
}

func uLawSample(code byte) int16 {
	u := uint32(code ^ 0xff)
	t := ((((u & 0x0f) << 3) + 0x84) << ((u >> 4) & 7)) - 0x84
	if u&0x80 != 0 {
		return int16(-int32(t))
	}
	return int16(t)
}

func aLawByte(s int16) byte {
	m := int32(s) + 4
	var v, sign uint32
	if m >= 0 {
		v = uint32(m) >> 3
		sign = 0x80
	} else {
		v = ((uint32(-m) + 7) >> 3) - 1
	}
	if v > 0x0fff {
		v = 0x0fff
	}
	exp := uint32(7)
	for exp > 0 && v < 0x20<<(exp-1) {
		exp--
	}
	mant := v >> 1
	if exp != 0 {
		mant = v >> exp & 0x0f
	}
	return byte((sign | exp<<4 | mant) ^ 0x55)
}

func aLawSample(code byte) int16 {
	u := uint32(code ^ 0x55)
	exp, mant := u>>4&7, u&0x0f
	t := (mant << 4) + 8
	if exp != 0 {
		t = ((mant << 4) + 0x108) << (exp - 1)
	}
	if u&0x80 == 0 {
		return int16(-int32(t))
	}
	return int16(t)
}

func f32Bits(s int16) uint32 {
	if s == 0 {
		return 0
	}
	var sign, v uint32
	if s < 0 {
		sign, v = 0x80000000, uint32(-int32(s))
	} else {
		v = uint32(s)
	}
	var leading uint32
	for v&0x8000 == 0 {
		v <<= 1
		leading++
	}
	return sign | (127-leading)<<23 | v<<8&0x007fffff
}

func f32Sample(bits uint32) int16 {
	if bits&0x7fffffff == 0 {
		return 0
	}
	exp := bits >> 23 & 0xff
	if exp > 127 {
		if bits&0x80000000 != 0 {
			return -32768
		}
		return 32767
	}
	if exp < 104 {
		return 0
	}
	v := (bits&0x007fffff | 0x00800000) >> (8 + 127 - exp)
	if bits&0x80000000 != 0 {
		if v > 32768 {
			return -32768
		}
		return int16(-int32(v))
	}
	if v > 32767 {
		return 32767
	}
	return int16(v)
}

func f64Bits(s int16) uint64 {
	if s == 0 {
		return 0
	}
	var sign uint64
	var v uint32
	if s < 0 {
		sign, v = uint64(1)<<63, uint32(-int32(s))
	} else {
		v = uint32(s)
	}
	var leading uint32
	for v&0x8000 == 0 {
		v <<= 1
		leading++
	}
	return sign | uint64(1023-leading)<<52 | uint64(v)<<37&0x000fffffffffffff
}

func f64Sample(bits uint64) int16 {
	if bits&0x7fffffffffffffff == 0 {
		return 0
	}
	exp := uint32(bits >> 52 & 0x7ff)
	if exp > 1023 {
		if bits>>63 != 0 {
			return -32768
		}
		return 32767
	}
	if exp < 997 {
		return 0
	}
	v := (bits&0x000fffffffffffff | uint64(1)<<52) >> (37 + 1023 - exp)
	if bits>>63 != 0 {
		if v > 32768 {
			return -32768
		}
		return int16(-int64(v))
	}
	if v > 32767 {
		return 32767
	}
	return int16(v)
}

func putLE32(p []byte, v uint32) {
	p[0], p[1], p[2], p[3] = byte(v), byte(v>>8), byte(v>>16), byte(v>>24)
}

func putBE32(p []byte, v uint32) {
	p[0], p[1], p[2], p[3] = byte(v>>24), byte(v>>16), byte(v>>8), byte(v)
}

func getLE32(p []byte) uint32 {
	return uint32(p[0]) | uint32(p[1])<<8 | uint32(p[2])<<16 | uint32(p[3])<<24
}

func getBE32(p []byte) uint32 {
	return uint32(p[0])<<24 | uint32(p[1])<<16 | uint32(p[2])<<8 | uint32(p[3])
}

func putLE64(p []byte, v uint64) {
	for i := range 8 {
		p[i] = byte(v >> (i * 8))
	}
}

func putBE64(p []byte, v uint64) {
	for i := range 8 {
		p[i] = byte(v >> (56 - i*8))
	}
}

func getLE64(p []byte) uint64 {
	var v uint64
	for i := range 8 {
		v |= uint64(p[i]) << (i * 8)
	}
	return v
}

func getBE64(p []byte) uint64 {
	var v uint64
	for i := range 8 {
		v = v<<8 | uint64(p[i])
	}
	return v
}

// MemorySource adapts interleaved PCM bytes of any supported external format
// to the native graph. The bytes are borrowed and must outlive the source.
type MemorySource struct {
	sourceMeta
	format     Format
	data       []byte
	offset     int
	frameBytes int
}

func NewMemorySource(data []byte, rate uint32, layout []Channel, format Format) *MemorySource {
	size := format.SampleSize()
	if rate == 0 || len(layout) == 0 || len(layout) > MaxChannels || size == 0 {
		return nil
	}
	s := &MemorySource{format: format, data: data, frameBytes: size * len(layout)}
	s.rate, s.channels, s.eof = rate, len(layout), true
	copy(s.layout[:], layout)
	return s
}

func (s *MemorySource) Available(count int) int {
	frames := (len(s.data) - s.offset) / s.frameBytes
	if frames > count {
		frames = count
	}
	return frames
}

func (s *MemorySource) Receive(dst []int16, count int) int {
	if available := s.Available(count); count > available {
		count = available
	}
	if max := len(dst) / s.channels; count > max {
		count = max
	}
	components := count * s.channels
	bytes := components * s.format.SampleSize()
	Decode(s.format, dst[:components], s.data[s.offset:s.offset+bytes])
	s.offset += bytes
	s.timestamp += uint64(count)
	return count
}
