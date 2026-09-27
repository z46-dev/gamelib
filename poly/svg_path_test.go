package poly_test

import (
	"testing"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"
	"github.com/z46-dev/gamelib/poly"
	"github.com/z46-dev/gamelib/vector"
)

func TestNewPolygonsFromSVGPathFlattensCommands(t *testing.T) {
	var polygons []*poly.Polygon[float64]
	var err error

	polygons, err = poly.NewPolygonsFromSVGPath[float64](
		"M 0 0 H 10 V 10 h -10 z M 20 0 C 20 10 30 10 30 0 L 30 10 L 20 10 Z",
		.1,
		vector.Vec2_0[float64](),
		1,
		0,
	)
	require.NoError(t, err)
	require.Len(t, polygons, 2)
	assert.Len(t, polygons[0].Reference, 4)
	assert.Greater(t, len(polygons[1].Reference), 4)
	assert.True(t, polygons[0].PointIsInside(vector.NewVec2(5.0, 5.0)))
}

func TestNewPolygonsFromSVGPathArcDetail(t *testing.T) {
	var coarse, fine []*poly.Polygon[float64]
	var err error

	coarse, err = poly.NewPolygonsFromSVGPath[float64]("M 0 0 A 10 10 0 0 1 20 0 L 20 20 L 0 20 Z", 3, vector.Vec2_0[float64](), 1, 0)
	require.NoError(t, err)
	fine, err = poly.NewPolygonsFromSVGPath[float64]("M 0 0 A 10 10 0 0 1 20 0 L 20 20 L 0 20 Z", .1, vector.Vec2_0[float64](), 1, 0)
	require.NoError(t, err)
	assert.Greater(t, len(fine[0].Reference), len(coarse[0].Reference))
}

func TestNewPolygonsFromSVGPathRejectsOpenOrInvalidPaths(t *testing.T) {
	var err error

	_, err = poly.NewPolygonsFromSVGPath[float64]("M 0 0 L 1 1", .1, vector.Vec2_0[float64](), 1, 0)
	assert.Error(t, err)
	_, err = poly.NewPolygonsFromSVGPath[float64]("M 0 0 L nope", .1, vector.Vec2_0[float64](), 1, 0)
	assert.Error(t, err)
}
