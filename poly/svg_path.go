package poly

import (
	"fmt"
	"math"
	"strconv"
	"unicode"

	"github.com/z46-dev/gamelib/vector"
	"golang.org/x/exp/constraints"
)

type svgPoint struct{ x, y float64 }

type svgPathParser struct {
	data string
	off  int
}

// NewPolygonsFromSVGPath converts closed SVG 2 path contours into polygons.
// flatness is the maximum permitted curve-to-polyline error in SVG units.
func NewPolygonsFromSVGPath[T constraints.Float](data string, flatness T, position *vector.Vec2[T], radius, rotation T) (polygons []*Polygon[T], err error) {
	var contours [][]svgPoint
	if float64(flatness) <= 0 {
		err = fmt.Errorf("poly: SVG path flatness must be positive")
		return
	}

	if contours, err = parseSVGPath(data, float64(flatness)); err != nil {
		return
	}

	polygons = make([]*Polygon[T], 0, len(contours))
	for _, contour := range contours {
		var points []*vector.Vec2[T] = make([]*vector.Vec2[T], len(contour))
		for i := range contour {
			points[i] = vector.NewVec2(T(contour[i].x), T(contour[i].y))
		}

		polygons = append(polygons, NewPolygon(points, position, radius, rotation))
	}

	return
}

// parseSVGPath parses SVG 2's interoperable path commands and flattens curves.
func parseSVGPath(data string, flatness float64) (contours [][]svgPoint, err error) {
	var (
		parser                        svgPathParser = svgPathParser{data: data}
		current, start, cubic, quad   svgPoint
		contour                       []svgPoint
		command                       byte
		hasCurrent, hasCubic, hasQuad bool
	)

	for {
		parser.skipSeparators()
		if parser.off == len(parser.data) {
			break
		}

		if isSVGCommand(parser.data[parser.off]) {
			command = parser.data[parser.off]
			parser.off++
		} else if command == 0 {
			err = parser.errorf("path must begin with a command")
			return
		}

		if command == 'Z' || command == 'z' {
			if !hasCurrent || len(contour) < 3 {
				err = parser.errorf("closepath requires a contour with at least three points")
				return
			}

			contours = append(contours, contour)
			contour = nil
			current, hasCubic, hasQuad = start, false, false
			command = 0
			continue
		}

		var first bool = true
		for parser.hasNumber() {
			var values []float64
			if values, err = parser.values(svgArgumentCount(command)); err != nil {
				return
			}

			if command == 'M' || command == 'm' {
				var point svgPoint = svgCoordinate(current, values[0], values[1], command == 'm' && hasCurrent)
				if first {
					if contour != nil {
						err = parser.errorf("open SVG subpaths cannot become polygons")
						return
					}

					current, start, contour, hasCurrent = point, point, []svgPoint{point}, true
					hasCubic, hasQuad = false, false
				} else {
					current, contour = point, appendSVGPoint(contour, point)
				}
			} else {
				if !hasCurrent {
					err = parser.errorf("drawing command appears before moveto")
					return
				}

				if err = svgApplyCommand(command, values, &current, &cubic, &quad, &hasCubic, &hasQuad, &contour, flatness); err != nil {
					return
				}
			}

			first = false
		}

		if first {
			err = parser.errorf("command %q has no parameters", command)
			return
		}
	}

	if contour != nil {
		err = fmt.Errorf("poly: open SVG subpaths cannot become polygons")
	}

	if len(contours) == 0 && err == nil {
		err = fmt.Errorf("poly: SVG path contains no closed contours")
	}

	if err == nil && !svgContoursAreSimpleAndDisjoint(contours) {
		err = fmt.Errorf("poly: SVG compound paths with overlapping contours or holes cannot become Polygon values")
	}

	return
}

func svgApplyCommand(command byte, values []float64, current, cubic, quad *svgPoint, hasCubic, hasQuad *bool, contour *[]svgPoint, flatness float64) (err error) {
	var (
		relative bool = command >= 'a'
		end      svgPoint
	)

	switch command {
	case 'L', 'l':
		end = svgCoordinate(*current, values[0], values[1], relative)
		*contour = appendSVGPoint(*contour, end)
	case 'H', 'h':
		end = *current
		if relative {
			end.x += values[0]
		} else {
			end.x = values[0]
		}

		*contour = appendSVGPoint(*contour, end)
	case 'V', 'v':
		end = *current
		if relative {
			end.y += values[0]
		} else {
			end.y = values[0]
		}

		*contour = appendSVGPoint(*contour, end)
	case 'C', 'c':
		var one, two svgPoint = svgCoordinate(*current, values[0], values[1], relative), svgCoordinate(*current, values[2], values[3], relative)
		end = svgCoordinate(*current, values[4], values[5], relative)
		*contour = flattenCubic(*contour, *current, one, two, end, flatness)
		*cubic, *hasCubic = two, true
	case 'S', 's':
		var one svgPoint = *current
		if *hasCubic {
			one = svgPoint{2*current.x - cubic.x, 2*current.y - cubic.y}
		}

		var two svgPoint = svgCoordinate(*current, values[0], values[1], relative)
		end = svgCoordinate(*current, values[2], values[3], relative)
		*contour = flattenCubic(*contour, *current, one, two, end, flatness)
		*cubic, *hasCubic = two, true
	case 'Q', 'q':
		var control svgPoint = svgCoordinate(*current, values[0], values[1], relative)
		end = svgCoordinate(*current, values[2], values[3], relative)
		*contour = flattenQuadratic(*contour, *current, control, end, flatness)
		*quad, *hasQuad = control, true
	case 'T', 't':
		var control svgPoint = *current
		if *hasQuad {
			control = svgPoint{2*current.x - quad.x, 2*current.y - quad.y}
		}

		end = svgCoordinate(*current, values[0], values[1], relative)
		*contour = flattenQuadratic(*contour, *current, control, end, flatness)
		*quad, *hasQuad = control, true
	case 'A', 'a':
		end = svgCoordinate(*current, values[5], values[6], relative)
		if values[3] != 0 && values[3] != 1 || values[4] != 0 && values[4] != 1 {
			return fmt.Errorf("poly: SVG arc flags must be 0 or 1")
		}

		*contour = flattenArc(*contour, *current, end, values[0], values[1], values[2], values[3] != 0, values[4] != 0, flatness)
	default:
		return fmt.Errorf("poly: unsupported SVG command %q", command)
	}
	*current = end
	switch command {
	case 'C', 'c', 'S', 's':
		*hasQuad = false
	case 'Q', 'q', 'T', 't':
		*hasCubic = false
	default:
		*hasCubic, *hasQuad = false, false
	}

	return
}

func flattenQuadratic(points []svgPoint, a, b, c svgPoint, flatness float64) []svgPoint {
	return flattenCubic(points, a, svgPoint{a.x + 2*(b.x-a.x)/3, a.y + 2*(b.y-a.y)/3}, svgPoint{c.x + 2*(b.x-c.x)/3, c.y + 2*(b.y-c.y)/3}, c, flatness)
}

func flattenCubic(points []svgPoint, a, b, c, d svgPoint, flatness float64) []svgPoint {
	if pointLineDistance(b, a, d) <= flatness && pointLineDistance(c, a, d) <= flatness {
		return appendSVGPoint(points, d)
	}

	var ab, bc, cd svgPoint = midpoint(a, b), midpoint(b, c), midpoint(c, d)
	var abc, bcd svgPoint = midpoint(ab, bc), midpoint(bc, cd)
	var middle svgPoint = midpoint(abc, bcd)
	points = flattenCubic(points, a, ab, abc, middle, flatness)
	return flattenCubic(points, middle, bcd, cd, d, flatness)
}

func flattenArc(points []svgPoint, start, end svgPoint, rx, ry, rotation float64, large, sweep bool, flatness float64) []svgPoint {
	rx, ry = math.Abs(rx), math.Abs(ry)
	if rx == 0 || ry == 0 || start == end {
		return appendSVGPoint(points, end)
	}

	var angle float64 = rotation * math.Pi / 180
	var cosine, sine float64 = math.Cos(angle), math.Sin(angle)
	var dx, dy float64 = (start.x - end.x) / 2, (start.y - end.y) / 2
	var x1, y1 float64 = cosine*dx + sine*dy, -sine*dx + cosine*dy
	var lambda float64 = x1*x1/(rx*rx) + y1*y1/(ry*ry)
	if lambda > 1 {
		var factor float64 = math.Sqrt(lambda)
		rx *= factor
		ry *= factor
	}

	var numerator float64 = rx*rx*ry*ry - rx*rx*y1*y1 - ry*ry*x1*x1
	var denominator float64 = rx*rx*y1*y1 + ry*ry*x1*x1
	var factor float64
	if denominator != 0 {
		factor = math.Sqrt(math.Max(0, numerator/denominator))
		if large == sweep {
			factor = -factor
		}
	}

	var cx1, cy1 float64 = factor * rx * y1 / ry, -factor * ry * x1 / rx
	var cx, cy float64 = cosine*cx1 - sine*cy1 + (start.x+end.x)/2, sine*cx1 + cosine*cy1 + (start.y+end.y)/2
	var begin float64 = math.Atan2((y1-cy1)/ry, (x1-cx1)/rx)
	var delta float64 = svgAngle((x1-cx1)/rx, (y1-cy1)/ry, (-x1-cx1)/rx, (-y1-cy1)/ry)
	if !sweep && delta > 0 {
		delta -= 2 * math.Pi
	} else if sweep && delta < 0 {
		delta += 2 * math.Pi
	}

	var maximumRadius float64 = math.Max(rx, ry)
	var step float64 = math.Pi / 2
	if flatness < maximumRadius {
		step = 2 * math.Acos(math.Max(-1, 1-flatness/maximumRadius))
	}

	var count int = max(1, int(math.Ceil(math.Abs(delta)/step)))
	for index := 1; index <= count; index++ {
		var theta float64 = begin + delta*float64(index)/float64(count)
		points = appendSVGPoint(points, svgPoint{cx + cosine*rx*math.Cos(theta) - sine*ry*math.Sin(theta), cy + sine*rx*math.Cos(theta) + cosine*ry*math.Sin(theta)})
	}

	return points
}

func svgAngle(ux, uy, vx, vy float64) float64 { return math.Atan2(ux*vy-uy*vx, ux*vx+uy*vy) }
func midpoint(a, b svgPoint) svgPoint         { return svgPoint{(a.x + b.x) / 2, (a.y + b.y) / 2} }
func pointLineDistance(point, a, b svgPoint) float64 {
	var dx, dy float64 = b.x - a.x, b.y - a.y
	if dx == 0 && dy == 0 {
		return math.Hypot(point.x-a.x, point.y-a.y)
	}

	return math.Abs(dy*point.x-dx*point.y+b.x*a.y-b.y*a.x) / math.Hypot(dx, dy)
}

func svgCoordinate(current svgPoint, x, y float64, relative bool) svgPoint {
	if relative {
		return svgPoint{current.x + x, current.y + y}
	}

	return svgPoint{x, y}
}

func appendSVGPoint(points []svgPoint, point svgPoint) []svgPoint {
	if len(points) == 0 || points[len(points)-1] != point {
		points = append(points, point)
	}

	return points
}

func svgContoursAreSimpleAndDisjoint(contours [][]svgPoint) bool {
	for i, contour := range contours {
		for edge := range contour {
			var next int = (edge + 1) % len(contour)
			for other := edge + 1; other < len(contour); other++ {
				var otherNext int = (other + 1) % len(contour)
				if next == other || otherNext == edge {
					continue
				}

				if svgSegmentsIntersect(contour[edge], contour[next], contour[other], contour[otherNext]) {
					return false
				}
			}
		}

		for other := i + 1; other < len(contours); other++ {
			if svgPointInContour(contour[0], contours[other]) || svgPointInContour(contours[other][0], contour) {
				return false
			}

			for edge := range contour {
				var next int = (edge + 1) % len(contour)
				for otherEdge := range contours[other] {
					var otherNext int = (otherEdge + 1) % len(contours[other])
					if svgSegmentsIntersect(contour[edge], contour[next], contours[other][otherEdge], contours[other][otherNext]) {
						return false
					}
				}
			}
		}
	}
	return true
}

func svgPointInContour(point svgPoint, contour []svgPoint) (inside bool) {
	for index, previous := 0, len(contour)-1; index < len(contour); previous, index = index, index+1 {
		var first, second svgPoint = contour[index], contour[previous]
		if (first.y > point.y) != (second.y > point.y) && point.x < (second.x-first.x)*(point.y-first.y)/(second.y-first.y)+first.x {
			inside = !inside
		}
	}
	return
}

func svgSegmentsIntersect(a, b, c, d svgPoint) bool {
	var abC, abD, cdA, cdB float64 = svgCross(a, b, c), svgCross(a, b, d), svgCross(c, d, a), svgCross(c, d, b)
	if (abC > 0 && abD < 0 || abC < 0 && abD > 0) && (cdA > 0 && cdB < 0 || cdA < 0 && cdB > 0) {
		return true
	}

	return abC == 0 && svgPointOnSegment(c, a, b) || abD == 0 && svgPointOnSegment(d, a, b) || cdA == 0 && svgPointOnSegment(a, c, d) || cdB == 0 && svgPointOnSegment(b, c, d)
}

func svgCross(a, b, c svgPoint) float64 {
	return (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x)
}

func svgPointOnSegment(point, start, end svgPoint) bool {
	return point.x >= min(start.x, end.x) && point.x <= max(start.x, end.x) && point.y >= min(start.y, end.y) && point.y <= max(start.y, end.y)
}

func svgArgumentCount(command byte) int {
	switch command {
	case 'M', 'm', 'L', 'l', 'T', 't':
		return 2
	case 'H', 'h', 'V', 'v':
		return 1
	case 'C', 'c':
		return 6
	case 'S', 's', 'Q', 'q':
		return 4
	case 'A', 'a':
		return 7
	}

	return 0
}
func isSVGCommand(value byte) bool {
	return value == 'M' || value == 'm' || value == 'L' || value == 'l' || value == 'H' || value == 'h' || value == 'V' || value == 'v' || value == 'C' || value == 'c' || value == 'S' || value == 's' || value == 'Q' || value == 'q' || value == 'T' || value == 't' || value == 'A' || value == 'a' || value == 'Z' || value == 'z'
}

func (p *svgPathParser) skipSeparators() {
	for p.off < len(p.data) && (p.data[p.off] == ',' || unicode.IsSpace(rune(p.data[p.off]))) {
		p.off++
	}
}

func (p *svgPathParser) hasNumber() bool {
	p.skipSeparators()
	return p.off < len(p.data) && !isSVGCommand(p.data[p.off])
}

func (p *svgPathParser) values(count int) (values []float64, err error) {
	values = make([]float64, count)
	for i := range values {
		if values[i], err = p.number(); err != nil {
			return
		}
	}

	return
}

func (p *svgPathParser) number() (value float64, err error) {
	p.skipSeparators()
	var start int = p.off
	if p.off < len(p.data) && (p.data[p.off] == '+' || p.data[p.off] == '-') {
		p.off++
	}

	for p.off < len(p.data) && p.data[p.off] >= '0' && p.data[p.off] <= '9' {
		p.off++
	}

	if p.off < len(p.data) && p.data[p.off] == '.' {
		p.off++
		for p.off < len(p.data) && p.data[p.off] >= '0' && p.data[p.off] <= '9' {
			p.off++
		}
	}

	if p.off < len(p.data) && (p.data[p.off] == 'e' || p.data[p.off] == 'E') {
		p.off++
		if p.off < len(p.data) && (p.data[p.off] == '+' || p.data[p.off] == '-') {
			p.off++
		}

		for p.off < len(p.data) && p.data[p.off] >= '0' && p.data[p.off] <= '9' {
			p.off++
		}
	}

	if start == p.off {
		err = p.errorf("expected number")
		return
	}

	value, err = strconv.ParseFloat(p.data[start:p.off], 64)
	if err != nil || math.IsNaN(value) || math.IsInf(value, 0) {
		err = p.errorf("invalid number")
	}

	return
}

func (p *svgPathParser) errorf(format string, args ...any) error {
	return fmt.Errorf("poly: invalid SVG path at byte %d: %s", p.off, fmt.Sprintf(format, args...))
}
