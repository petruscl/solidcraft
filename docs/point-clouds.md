# Point clouds

A point cloud is scanned points kept in the design as a reference to model from (#5151): a
lidar or SLAM map, a photogrammetry result, a part from a handheld scanner. It is drawn as dots
in the viewport, depth-tested with the bodies, and never becomes a body; nothing in the timeline
depends on it.

## Files

| Extension | What is read |
|-----------|--------------|
| `.ply` | ASCII, binary little-endian and binary big-endian PLY: the `vertex` element's `x`, `y`, `z` (any numeric type) and its `red`, `green`, `blue` when present (bytes, 16-bit or 0…1 floats). Every other scalar vertex property (intensity, a class, a time…) is kept, by its name in the file, to colour and filter the cloud by; it is whole-numbered when its type is an integer. The `edge` element (`vertex1`, `vertex2`) and the `face` element (`vertex_indices`, a face as a fan of triangles) become segments and triangles between the points, with their own properties. Other elements are passed over. |
| `.pcd` | The Point Cloud Library's PCD, with its points stored as text (`DATA ascii`), as binary rows (`binary`) or as an LZF-compressed block (`binary_compressed`): the fields `x`, `y`, `z` (any numeric type) and the packed `rgb` or `rgba` field when present (its alpha is passed over). Every other field with one value a point (intensity, a label, a normal's parts…) is kept, by its name in the file, to colour and filter the cloud by; it is whole-numbered when its `TYPE` is `I` or `U`. A field with several values a point (a descriptor) and the padding fields named `_` are passed over. A grid of points (`WIDTH` by `HEIGHT`) is read as its points in order, and the points it marks as missing (`nan`) are left out with a warning. `VIEWPOINT`, where the scanner stood, is not applied: the points keep the file's coordinates. |
| `.e57` | The open file for 3D scans (ASTM E2807), as laser scanners and their software write it. Every scan in the file is read into one cloud, each moved by the position and rotation the file gives it (its `pose`). A point's position is `cartesianX`, `cartesianY`, `cartesianZ`, or `sphericalRange`, `sphericalAzimuth`, `sphericalElevation` turned into them; the values may be floats or scaled whole numbers. `colorRed`, `colorGreen`, `colorBlue` are the colours, over the range the scan's `colorLimits` gives, and `intensity` is kept to colour and filter the cloud by. The points the file marks as having no position (`cartesianInvalidState` or `sphericalInvalidState`) are left out with a warning. The pictures an E57 file can hold, and fields other than these, are passed over. Every page's checksum is checked, and a damaged file is refused. |
| `.xyz`, `.pts`, `.asc` | Text, a point per line: `x y z`, optionally followed by `r g b` (six numbers) or by an intensity and `r g b` (seven or more, as PTS files write it). Spaces, tabs, commas or semicolons separate the numbers; `#` and `//` start comments; a PTS file's first line (its count) is skipped. An `.asc` file that is an ESRI grid of heights (it starts with `ncols`) is refused: it holds rows of heights, not points. |

A PLY file with faces can also be inserted as a mesh body with **Insert Mesh**
(`file.insert_mesh`), which makes it solid geometry rather than a reference.

Point cloud files say nothing about their length unit, except E57 files, which are always in
metres. `units` (`mm`, `cm`, `m`, `in`, `ft`) says what it is; the default is millimetres, as for
every other import, and metres for an E57 file. Lidar and SLAM maps are usually in metres. The unit can be changed afterwards (Browser › Point Clouds › Edit Point Cloud,
or `pointcloud.edit` with `units`): the points are scaled from the unit they came in as.

Many scanners, phone scanning apps and photogrammetry tools write their files with Y up, so such
a scan comes in lying on its back in SolidCraft, which is Z up. `up: y` on insert, or **Up axis**
› Y in the Edit Point Cloud card (`pointcloud.edit` with `up`), turns the points a quarter turn
about X so the file's Y is the design's Z. The turn is in the cloud's own frame: its placement is
kept, and `up: z` puts the points back as the file has them. A cloud centred on insert is centred
after the turn.

## Exporting

`pointcloud.export` writes the points that are shown (after filters and erasing), where the clouds sit in the design: `path` (its extension picks `.ply`, `.e57`, `.pcd`, `.xyz`, `.pts` or `.asc`), `clouds?` (default: every visible cloud), `separate?` (one file per cloud, named `path-stem` plus the cloud's name), `units?` (`mm`, the default, `cm`, `m`, `in` or `ft`; E57 is always in metres) and `overwrite?`. No file that exists is replaced without `overwrite: true`; every destination is checked before anything is written. `not_stored` in the result names what the format cannot hold. In the app, **Export…** on a cloud in the Browser, or the command with no parameters, asks for these and then for the file. `text` true writes a `.ply` as text (ASCII) instead of binary.

| Format | Normals | Colours | Other point properties | Edges and faces |
|---|---|---|---|---|
| PLY (binary) | yes | yes | yes | yes |
| PCD (binary) | yes | yes | yes | no |
| E57 | yes (normals extension) | yes | intensity only | no |
| XYZ, ASC (text, with a `//X Y Z ...` header) | yes | yes | intensity only | no |
| PTS | no | yes | intensity only | no |

Several clouds in one file (other than E57, which keeps one scan per cloud) keep only the properties all of them have. The files follow the published format rules; reading them in a particular other program is not part of the tests.

## Reloading

A cloud remembers where its file was (`source`, the absolute path it was inserted from), so a
file that changed can be read again: **Reload from file** in the Edit Point Cloud card, or
`pointcloud.reload`. The points, colours, segments, triangles and properties are replaced; the
name, placement, units, up axis, point size and colouring are kept, and so are the filters on properties
the file still has. A filter on a set of named values goes when the file no longer names them.
Colouring by a property the file no longer has goes back to the file's colours. The file is read
under the limit the cloud was inserted with (`max_points`), so the same file reads as the very
same points and a file that grew comes in whole unless it exceeds that limit, when it is thinned
as an insert would thin it. The file is read beside the window, with
progress and Cancel. A cloud opened from a design saved before it remembered its file cannot be
reloaded. A file on another computer (`\\host\share`) is treated as a linked design's is:
**Reload from file** asks before it connects to that server, and `pointcloud.reload` is refused
until the server is allowed in Preferences.

## Colours

**Color By** in the Edit Point Cloud card (or `color_by`) says how the points are coloured:

- `file` (the default): the file's colour of each point, grey when it has none.
- `single`: one colour (`color`) for every point.
- `height`: a ramp by design Z, blue low through cyan, green and yellow to red high. It runs
  between two heights (`color_range`, mm). By default they are worked out from the points: all
  but the lowest and highest 2 %, so a few stray points don't flatten the ramp.
- any property's name (`x`, `y`, `z` or one of the file's): the same ramp over the property's
  values or, for a whole-numbered property, a palette of ten colours (its value modulo ten;
  negative values grey). By default the ramp runs exactly over the values the property takes on
  the points every filter keeps, so filtering re-spreads the colours over what is left.

A ramp's range is a [range track](#range-tracks) in the card; touching it sets the range and
turns **Automatic Range** off, and ticking the box (or a double click beside the range) gives
it back. `color_range: null` does the same from a command.

A whole-numbered property may name its values with a PLY comment, `property: 0 name, 1 other
name, -1 none` (for example `comment role: 0 outer wall, 1 inner wall`). Coloured by it, the
card shows a legend, a swatch and a name per value; clicking a name shows or hides that value.

## Edges and faces

A cloud read from a PLY file with edges or faces draws them between its points: triangles
filled, segments as lines or, when they have `width` and `height` properties, as beads of that
stadium cross-section (a tube when the two are equal), meeting mitred where one runs into the
next. Points no segment or triangle ends on stay dots, of the cloud's point size. A point that
can't be read (not a finite number, or out of range) is left out with a warning, and so are the
segments and triangles that end on it.

A property on the points varies along the segments and across the triangles that meet there;
one on the segments or triangles is constant on each. Colours follow the same rule, and a range
filter cuts an element exactly where its value crosses an end of the range, so a filter on a
time property replays a path as it was drawn. A range track weighs each element by its measure,
each kind over its own total: a dot counts 1, a segment its length, a triangle its area.

## Filters

A filter keeps the points whose property lies in a range (both ends included) or, for a
property with named values, is one of a set of values. Only what every filter keeps is shown; a
cloud has at most 8 filters, and the view applies the first 4. Selecting, erasing, exporting, measuring loose pieces and noise, fitting shapes and clicking a point follow the view: what it shows can be taken, and what it hides is left as it is. **Filter by** in the card adds
one over a property's whole span (or with all its named values); × removes it. Filters change
what is drawn, never the points the design holds.

## Range tracks

Each range filter, and a ramp's range, is edited on a track, as a range is in an audio editor.
The track draws how much of the cloud lies at each value: a histogram of the property over what
the *other* filters keep, stacked by colour, so it is also the colour legend. A thin strip above
it shows the property's whole span, with the part the track shows framed.

- Drag an end or the band between them to move them; drag elsewhere to draw a new range.
  Shift-click brings the nearer end to the pointer.
- Double-click the band to fit the track to it; double-click beside it for the whole span.
  The wheel or a pinch zooms around the pointer, a sideways scroll pans, and dragging in the
  strip moves the framed part.
- An end snaps to a value where the colour changes when no other change is near at this zoom;
  a whole-numbered property's ends snap to whole numbers. ⌥ moves ten times slower, without
  snapping.
- Once the track is touched, ← and → bring the part touched last to the previous or next colour
  change (one pixel with ⌥, or where there is none).
- **Start**, **End** and **Length** are fields too; Length keeps the start. A value typed with a
  sign is relative: `+30` moves it by 30.
- **▶ Play** (or Space) moves the part touched last across the track in 20 seconds: an upper
  end grows the range, the band slides it, a lower end wipes it. The track follows it, and an
  automatic colour range follows it too. Touching the range stops it.

## Size

A cloud keeps at most `max_points` points (5,000,000 unless asked, at most 20,000,000); a larger
file is thinned evenly, one point in *n*, and the result says how many were kept. Thinning would
cut a file's edges and faces, so a thinned file leaves them out, with a warning; raise `max_points`
to keep them. A cloud holds at most 20,000,000 segments and as many triangles. Files up to
1 GiB are read; a larger one is read when the limit for STEP and import files is raised
(Preferences › General › Largest file to open, or `--max-file-size`), and a file over the limit is
refused before it is read, saying how to raise it. The points are stored single precision relative
to the cloud's first point (kept double precision), so a scan far from the origin keeps its
detail; they travel inside the design file as a binary part (12 bytes a point, 3 more with
colours).

## Deviation from a body

`pointcloud.deviation` measures how far a scan lies from a CAD body. Give either a point cloud
(`cloud`, by id or name) or a mesh body (`mesh`, by its placed body name). Both inputs keep their
current placements. Measuring leaves the design and its undo history unchanged.

For example, to check a partial STL or OBJ scan called Scan against a part called Housing, use

```json
{"command": "pointcloud.deviation", "params": {"mesh": "Scan", "body": "Housing", "tolerance": 0.1, "per_point": true}}
```

The command samples the mesh body's stored vertices in index order. A vertex shared by several
triangles counts once. Indices in `worst` and `failures` refer to the placed mesh, whose vertex
order can differ from the file's. The result gives `mesh` and `mesh_vertices` in place of
`cloud` and `cloud_points`. The cloud's `point_precision_mm` field is absent for a mesh.

- **Exact geometry.** Each distance is the kernel's closest-point solve on the body's faces as they
  are trimmed, with their edges and vertices. A point past a face's edge is measured to that edge,
  not to the face's unbounded surface. The display mesh plays no part, so a finer or coarser view
  gives the same result. The reference `body` must have exact faces.
- **Sign.** For a body that encloses a volume, measured on all its faces, each distance has a sign:
  positive outside the material, negative inside it, zero on the boundary within the body's own
  tolerance. The kernel's exact point classification decides the side. A face set (`faces`) or an
  open body has no inside, so its distances are unsigned and `signed: true` is refused.
- **Sampling.** At most `max_samples` points are measured (100,000 unless asked). A larger scan is
  sampled at every *n*-th point, from the first point, with *n* the smallest whole number that keeps
  the count within the limit. The result gives `sample_step`, `sampled`, `measured`
  and `failed`, and `sampled` = `measured` + `failed`. A point the kernel cannot measure is listed in
  `failures` and left out of the statistics; it never counts as 0.
- **Statistics.** `mean_abs_mm`, `rms_mm`, `max_abs_mm`, `mean_signed_mm` (signed only) and
  `within_tolerance` count each measured point once; they are not weighted by area.
  `within_tolerance_fraction` is `within_tolerance` / `measured`. With no measured point, each is
  `null`, not 0. `worst` lists the farthest points with their closest point on the body, and
  `per_point: true` adds every distance in sampling order.
- **Filters and visibility** are ignored by default. For a cloud, set `shown_only: true`
  to apply visibility and up to four point filters before sampling. This uses the placed
  points, regardless of camera position or occlusion. A hidden cloud, or one in a hidden Point
  Clouds folder, gives no measurements. The filters are read as the 3D view reads them: limits
  as 32-bit floats, ends included, and of a property's named values only those less than 32
  above the smallest.
  The command refuses mesh inputs, filters on other elements and more than four filters
  with this option. `left_out` counts excluded points before sampling. `left_out_by` lists
  the active filter properties or `visibility`. With `per_point: true`, `sample_indices`
  maps the distances back to the original cloud.

What the numbers do and do not say:

- **Numerical accuracy.** The kernel solves each distance on the exact geometry;
  `body_tolerance_mm` is the body's own tolerance. The cloud stores its coordinates as 32-bit floats,
  and `point_precision_mm` says how far a stored point may lie from the value in its file.
- **Sampling error.** `max_abs_mm` is the largest distance among the measured points, not a
  certified maximum. A point missing from the scan or skipped by sampling may lie farther.
- **Coverage.** The distances go from the points to the body only. A part of the body with no
  points near it does not show up, so a missing feature or a gap in the scan can go unseen.
- **Scanner uncertainty.** The scanner's own noise and errors are in the points, and the command
  cannot tell them apart from a real difference in shape. The result is a sampled geometric
  comparison, not a check of conformity to a specification.

## Coloring by deviation

`pointcloud.color_deviation` measures every point against a closed body, as above, and colors the cloud by the signed distance: excess and lacking material have their own limits, and `show` hides the points within or out of them without deleting any. The distances stay on the cloud as the `solidcraft.deviation` property and the side of the limits as `solidcraft.deviation_state`, whose value names carry the limits; both names are reserved. While a cloud is colored by deviation, the view draws the color scale as a tall bar at its right, below the navigator and left of panels docked there: excess at the top, lacking at the bottom, values in mm, the limits marked and the body named; it says when the body changed since it was measured (color the cloud again). In a short window the bar shrinks and leaves values out. Moving or turning the cloud, or changing its units or up axis, removes the coloring, and `pointcloud.edit` says so with `deviation_removed`; renaming and hiding keep it. The closest points are solved in batches on several copies of the body, one a thread.

`mode` is `tri_state` (default: three flat colors, green within the limits, red excess, blue lacking, set by `within_color`, `excess_color` and `lacking_color` as `#rrggbb`) or `rainbow` (blue, cyan, green, yellow, orange, red, green at zero, from `-range_minus` to `+range_plus`, continuous or in an odd number of `bands`; values beyond an end take its color). `not_measured_color` applies to both. The limits `excess` and `lack` drive the counts and `show` in both modes and are marked on the legend. A second call on the same body, placement and points reuses the stored distances (`reused_distances` in the result), so changing colors, limits or `show` does not measure again. Long measures report their progress and stop when cancelled, leaving the design as it was.

## Aligning a cloud to a body

`pointcloud.align_to_body` moves a cloud, and only the cloud, to fit a body's surfaces, starting from where the cloud is, which must be within `max_distance` (5 mm unless asked). Each step takes the exact closest point of up to `samples` cloud points with the surface normal there, and moves the cloud onto the tangent planes. Points past a face's edge, and points much farther than the others, do not guide the step.

- **Best fit** (no `faces`): every point near the body guides the fit. A manufacturing error is spread over the part.
- **Datum alignment** (`faces`): only points whose closest point lies on those faces guide the fit, so an error elsewhere is measured whole. Motions the faces do not hold are left as they were (`constrained_dof` says how many of the six are held).

The result gives the RMS distance and the share within `tolerance` before and after, on all sampled points for a best fit and, for a datum alignment, on the points that lie on the datum faces where the fit ends, and the share of all sampled points within tolerance of any face. A datum alignment also gives `datum_points_before` and `datum_points_after`, the sampled points on a datum face where the fit started and ended: the two can differ, so read the datum distances with them. When no placement fits better than the current one, the cloud is not moved. A move is one undo step and removes the cloud's deviation colors, which would be out of date. It is a local fit: from a poor start it can settle on the wrong faces.

## Tracing a scan in a sketch

A sketch can be drawn over a scan with the ordinary sketch tools (#14352). Turn on **Snap to
point clouds** in the Sketch Palette, under Snap, while a sketch is open in a design with a point cloud (or `ui.prefs`
`sketch_snap_to_point_clouds`). It is off by default and kept for the next sketch.

While a sketch tool places a point, a shown sample of a cloud near the cursor takes the snap
(**Scan**). The point goes where the sample projects straight onto the sketch plane, along the
plane's normal. It does not go where the cursor's ray meets the plane, which depends on the
view. The view shows the sample itself as a ring and a dashed line from it to the point. A label
says how far the sample lies off the sketch plane: the point is a projection, not a measurement
on the plane.

- **What can snap.** Only samples the view shows: a hidden cloud, a sample a filter hides and a
  sample a section cuts away take no snap. A sample behind a body is hidden by it. A sample takes
  the snap within a few pixels of the cursor, as a point cloud is picked. Of several samples in one
  cloud, those on the front surface count, a back wall behind them does not; of those, the nearest
  to the cursor wins, then the nearest to the eye, then the lower point index. Between two clouds,
  the sample nearer the cursor on screen wins, as when the cursor hovers a cloud. The same view and
  cursor give the same sample every time.
- **What comes first.** The sketch's own points, the model's vertices and the sketch's curve
  crossings and line midpoints win over a sample, so a traced outline still closes on its own
  points. A line end on a sample stays there: the Line tool's horizontal and vertical snap does not
  move it off the sample. A typed length or angle still wins.
- **Only while drawing.** Placing a dimension's text and pasting at the cursor take no sample.
- **No link to the cloud.** The point keeps plain sketch coordinates, as a point typed in would.
  Nothing records which sample it came from. Moving the cloud, changing its units or up axis,
  reloading it or deleting it leaves the sketch as it is. Undo, redo, saving and opening keep the
  point where it was placed. To follow a moved scan, trace it again.

Scripts and agents get the projection without the UI: `view.pick` with `sketch` (a sketch id)
gives each point-cloud hit `sketch_point`, where it projects onto that sketch in sketch
coordinates (mm), and `off_plane`, its signed distance from the plane along the normal (mm),
computed as the snap computes them for its sample. The sample can differ: between two clouds
`view.pick` ranks hits by depth, nearest the eye first, while the snap takes the sample nearer the
cursor on screen.

## Fitting a plane, a circle or a cylinder

`pointcloud.fit_feature` fits a `plane`, a `circle` or a `cylinder` to the selected points of the shown clouds, or, with `box`, to the shown points in it. What a filter hides and hidden clouds never count, and each cloud is where its placement puts it. The fit minimizes the orthogonal distances to the shape, about the middle of the points, so clouds far from the origin lose no accuracy.

`outliers` leaves points out: farther than `sigma` robust standard deviations (the default, 3), a `ratio` of the farthest, farther than a `distance` in mm, or `none`. `axis` is the axis of a cylinder or the normal of a plane or circle: a starting guess, or kept as given with `fixed`. A circle lies in the `plane` given (`XY`, `XZ`, `YZ`, a construction plane, or a normal and origin) or in one estimated from the points (their own plane, or the axis of the wall they make). With `sampling: "wall"` the points are on the circle itself; with `edge` they are the face around a hole or the end of a pin, and the circle is its boundary, known only as well as the points of the face are dense there (below). `offset` and `thickness` keep only the points of a slab about the plane. `side` says hole or pin; by default the normals tell, when the points have them.

The reply gives the shape, the RMS and largest distance, the 1st and 99th percentiles and the extremes of the signed distances with where the extremes are, the points used and left out, the covered angle, the standard errors of radius and center, the point spacing, and `unstable` with `warnings` for short or shallow arcs. These are errors of the fit, not a measurement uncertainty. Shapes the points do not determine are refused with what to do: points on a line, too few points, a plane given as a cylinder, or an arc about as shallow as its noise.

Without `create` or `color` nothing changes. `create` makes a construction plane for a plane, a sketch circle (or with `"point"` a center point) for a circle and a construction axis for a cylinder, named with the diameter and RMS. `color` colors the fitted points by their distance to the shape between P1 and P99, as Color by Deviation does. Either is one undo step. The element does not follow later changes to the points.

In the window, the Point Clouds plugin's Plane, Circle and Cylinder buttons open a panel over the selected points that shows the result first, then has Show Residual and Create.

The normal of a circle taken from the points is the surer of two: that of the plane of the points and the axis of the wall they make. `plane_source` says which, and `normal_std_error_deg` (`direction_std_error_deg` for a cylinder's axis) its standard error, warned about above 0.1 degrees. An `axis` that is not `fixed` picks the face, or the axis, near it. When no face lies within 30 degrees of it, the face the points make best is fitted and the reply says so. A fitted direction whose standard error cannot be worked out is warned about too. A cylinder whose axis is `fixed` is solved by `cad_geom::cylinder::fit_along`.

A `plane` that is named (`XY`, a construction plane) or given with an `origin` is where the center is put. Given as `{"normal": [x, y, z]}` alone, it is only a direction and the circle stays at the height of its points; the panel's Projection plane works this way.

By the edge of a face (`sampling` `edge`) the circle errs to one side, a hole reading larger and a pin smaller, by how far the face's points stop from its edge: in each of the 16 to 360 sectors the edge is sought in, one over (points per mm² times the sector's width), the density taken over 20 point spacings or as far as the face goes, then averaged over the sectors; points at random reach about twice that. Twice is warned about and added to the standard errors, not corrected. Scan lines more than 10 times as far apart as the points along them can still err by more than is told. With `sampling` `wall`, an RMS above 0.05 mm with the points within 0.6 of that RMS of a plane fitted to them, or normals along the axis, are warned about as a flat face and marked `unstable`. Other points with an RMS above 0.05 mm and 2% of the radius, as with some of the face or a chamfer selected too, are only warned about. A cylinder is checked the same way. Where the face is filled at its middle, as the end of a pin, `side` has to say hole or pin.

More than a fifth of the points left out as outliers is warned about, unless a `ratio` asked for it. Coloring removes the filters set on distances shown before, and says so (`filters_removed`).

## Brush size and filters in the window

With the plugin's Brush on, `+` (or `=`) makes the brush larger and `-` smaller, also on the numeric keypad, in steps proportional to its size and within the limits of the Brush Size card; held, the key repeats. A change in the middle of a stroke applies to the whole stroke. PageUp and PageDown still zoom, and without the brush `+` and `-` zoom as before.

Select Shown needs a filter: set one under **Filter by** in the cloud's **Edit Point Cloud** card.

A cloud with a filter says so, so that hidden points are not taken for erased ones: its row in the Browser has a funnel, whose tooltip gives the points shown and all of them and which opens the Edit Point Cloud card, and while a shown cloud is filtered a notice over the view counts the hidden points, with **Remove Filters** to show them all again in one undo step.

## Align Scan

In **Align Scan**, pick points for the primary plane, direction and **Origin**. Once the live
preview moves the point cloud, click the points where the preview shows them to add or remove
origin picks. Align Scan uses their positions in the original cloud to calculate the alignment.
Scripted `view.pick` calls use the stored point cloud placement, even while the preview is open.

## Commands

- `pointcloud.insert` — `path`; `name?`, `units?`, `up?` (`z` or `y`), `max_points?`, `center?` (move the middle of
  its base to the origin), `point_size?` (pixels), `color_by?` (`file`, `single`, `height` or a
  property's name), `color?` (`[r, g, b]` 0…1; alone it means `single`, `null` means `file`),
  `color_range?` (`[low, high]`, or `null` for the automatic range; `height_range` is the same),
  `filters?` (`[{"property": …, "range": [low, high]}` or `{"property": …, "values": [whole
  numbers]}]`, or `null` for none).
- `pointcloud.edit` — `cloud` (id or name); `name?`, `visible?`, `point_size?`, `color_by?`,
  `color?`, `color_range?`, `filters?`, `units?`, `up?`, `matrix?` (a rigid placement, as
  `occurrence.move` takes it).
- `pointcloud.reload` — `cloud`; reads its file again (see [Reloading](#reloading)).
- `pointcloud.reorder`: `clouds`, `before?`; moves clouds in the list (the Browser, forms and `pointcloud.list` follow it, and it is saved), keeping the order they have among themselves. Nothing else about a cloud changes. One undo step, none when the order stays. In the Browser, drag the rows.
- `pointcloud.normals`: `clouds`, `radius?` (mm), `recompute?`, `orient?` (default true), `flip?`. Computes normals from each point's neighbors and orients them, each unconnected group outward, or up where it is flat. A cloud that has normals keeps them unless `recompute`. Per cloud: `action`, `radius` (the typical neighborhood actually used, the median over the points: a requested radius that the limit of 48 neighbors shortens is reported shorter), `computed` (the share of points that got a normal), `oriented` (the share whose side was told, outward or up: not a flat group standing on edge), `groups`, `without_normal`. The side of a point that was not oriented is arbitrary: `flip` turns the normals if they point the wrong way. One undo step; a canceled or refused run changes nothing.
- `pointcloud.delete`.
- `pointcloud.select`: picks points into a selection that the view highlights and that lasts until the points change. It is not saved and takes no undo step. One of: `view` with `polygon` (3 to 2000 corners in normalized device coordinates); `view` with `path` (1 to 4000 places of a brush stroke), `radius` (pixels) and `size` ([width, height] of the view in pixels); `box` (two corners in mm); `property` with `range` or `values`; `shown: true` (what the filters of the clouds that have some keep, so a filter becomes a selection); or `op: invert` (the takeable points that are not selected). `clear: true` empties it and no area only reports it. `clouds?` (default every shown cloud), `op?` (`replace`, `add`, `subtract` or `invert`), `visible_only?` (only the front surface, seen with `view`, else as the window shows the design). Only points the filters keep are ever selected. Result: `selected`, `clouds: [{cloud, selected}]`.
- `pointcloud.fit_feature`: `kind` (`plane`, `circle`, `cylinder`); `clouds?`, `box?`, `outliers?`, `axis?`, `plane?`, `sampling?`, `offset?`, `thickness?`, `side?`, `color?`, `create?` (see [Fitting a plane, a circle or a cylinder](#fitting-a-plane-a-circle-or-a-cylinder)).
- `pointcloud.apply_selection`: `action` (`erase`, `keep`, `split`). `keep` erases the other points of the clouds that have some selected, `split` moves the selected ones to a new cloud of each. Points a filter hides are never erased, and a hidden cloud is not touched: it keeps its selection and is named in `hidden_clouds`. When a cloud would be left empty the whole call is refused, naming it, and nothing changes; delete that cloud, or hide it to leave it as it is. Result: `points` (those acted on), `erased`, `new_clouds`, `hidden_kept`, `hidden_moved` (selected points a filter hides since, which `split` moves along), `hidden_clouds`. One undo step.
- `pointcloud.components`: `clouds?`, `gap?` (mm; default three point spacings), and at most one of `seed` (`{cloud, point_index}` or `[x, y, z]`), `except_largest`, `smaller_than` (pieces of fewer points), with `op?` and `visible_only?`. `seeds` gives several pieces in one call, each `{cloud, point_index, op?}` or `{at: [x, y, z], op?}` (`op` is `add` unless said), applied in order after one grouping; a seed that is not a shown point is passed over. Points within `gap` of one another, directly or through others, are one piece; pieces are per cloud and hold only points the filters keep. Result: `gap`, `suggested_gap`, `total`, `pieces: [{cloud, points, bounds}]` (the 200 largest) and `selected`. It deletes nothing.
- `pointcloud.denoise`: `cloud`, `method?` (`neighbors`, the default, or `plane`). `neighbors` takes `neighbors?` and `sigma?` and erases the points far from their neighbors compared with the rest of the cloud. `plane` looks at each point's neighbors within `radius` and erases the point when a surface explains them and it lies farther than `max_error` from that surface. Spared are the points on the plane of their neighbors, on a curved surface fitted to the nearest 8 to 32 of them (a fillet, a hole) and on one of the faces at an edge or a corner. A point is left alone, and counted in `unjudged`, when it has too few neighbors, when no surface explains them, or when two faces meet closer than the points resolve. Curves of radius close to the point spacing therefore keep their strays. `radius` and `max_error` default from the measured noise and are reported with it (`noise`, `radius`, `max_error`, `spared`, `unjudged`). With both methods the points a filter hides stay, still serve as neighbors and are counted in `hidden_kept`. `preview: true` erases nothing and selects what would be erased, in place of this cloud's selection; `visible_only?` with it keeps to the front surface. Result: `removed`, `points`, `selected` and those of `plane`. A removal is one undo step.
- A command's `cloud` or `clouds` takes an id or a name. A number is an id first and a name only when no cloud has that id. A string is a name first, then an id written as text; the 26 characters of an id that is not a number are always that id. A name that several clouds share is refused, naming their ids.
- `pointcloud.merge`: `clouds` (two or more, by id or name; there is no "all"), `name?`, `keep_originals?` (default true); one new cloud holding the others' points where they sit, the sources hidden, or removed with `keep_originals` false. The result's `originals_kept` says which. The window's Merge command lists the clouds picked in the Browser for confirmation, hidden ones marked, and asks whether to keep them. Kept: the point properties every source has, normals (turned by each cloud's placement) and colours when all have them. Every point of the chosen clouds goes into the new one, those a filter hides too. `discarded` names the rest. A cloud inserted with Y up by an earlier version may hold normals that were never turned: `pointcloud.merge` and `pointcloud.export` detect this against the points and write them corrected, or warn in `warnings` when they cannot tell. In the window both run off its thread with progress and Cancel; a canceled merge changes nothing, a canceled export leaves no partial file, and a multi-file export that fails names the files already written. The export's progress counts the points gathered and written. Both go on when another design is shown: the export reports where it ends, and a merge is applied when its design is shown again, or given up, saying so, if that design was closed.
- In the window, the Show/Hide key (V) hides and shows the clouds picked in the Browser, with whatever else is selected, in one undo step. F2 renames them when nothing else is selected: one in its row, several after one name, numbered in Browser order as F2 numbers several bodies, in one undo step.
- `pointcloud.export`: see [Exporting](#exporting).
- `pointcloud.restore`: `checkpoint`; the clouds that moved since that checkpoint go back, with the colours by deviation the move removed, as one undo step.
- `pointcloud.deviation` — `cloud` or `mesh`, `body`; `faces?`, `tolerance?` (mm, default 0.1),
  `max_samples?`, `shown_only?`, `signed?`, `worst?`, `per_point?` (see [Deviation from a body](#deviation-from-a-body)).
- `pointcloud.color_deviation`: `cloud`, `body`; `excess?`, `lack?`, `show?`, `mode?`, colors, `range_minus?`, `range_plus?`, `bands?` (see [Coloring by deviation](#coloring-by-deviation)).
- `pointcloud.align_to_body` — `cloud`, `body`; `faces?`, `tolerance?`, `max_distance?`, `iterations?`, `samples?` (see [Aligning a cloud to a body](#aligning-a-cloud-to-a-body)).
- `pointcloud.list` — each cloud with its `source`, its segment and triangle counts, its properties (name, whole-numbered or not, span, named
  values), its filters and its ramp's range as drawn (`color_range`).
- `view.pick` — with `clouds: true` (or `cloud_radius`, or `point_px` in the app) picks cloud
  points; `sketch?` adds each hit's `sketch_point` and `off_plane` on that sketch (see
  [Tracing a scan in a sketch](#tracing-a-scan-in-a-sketch)).
- `doc.open` opens a point cloud file as a new design holding it; dropping one on the window
  adds it to the open design.

## Example

```json
{"command": "pointcloud.insert", "params": {"path": "glim-points.ply", "units": "m", "color_by": "height"}}
{"command": "pointcloud.edit", "params": {"cloud": "glim-points", "color_by": "intensity", "filters": [{"property": "z", "range": [0, 2500]}]}}
```
