/**
 * Procedural test meshes for navmesh generation tests.
 *
 * Every generator returns an indexed triangle mesh: `positions` is [x, y, z, ...],
 * `indices` is [a, b, c, ...]. Walkable surfaces are wound so their normals point up.
 * Sizes are modest so a solo or tiled build takes well under a second.
 */

export type TestMesh = {
    positions: number[];
    indices: number[];
};

type V3 = [number, number, number];

/** incrementally builds an indexed mesh, sharing vertices only where a generator asks for it */
class MeshBuilder {
    positions: number[] = [];
    indices: number[] = [];

    vertex(v: V3): number {
        this.positions.push(v[0], v[1], v[2]);
        return this.positions.length / 3 - 1;
    }

    /** adds a triangle, flipping it if needed so its normal y has the requested sign (0 = keep as given) */
    triangle(a: number, b: number, c: number, normalYSign: -1 | 0 | 1 = 0) {
        if (normalYSign !== 0) {
            const p = this.positions;
            const e0x = p[b * 3] - p[a * 3];
            const e0z = p[b * 3 + 2] - p[a * 3 + 2];
            const e1x = p[c * 3] - p[a * 3];
            const e1z = p[c * 3 + 2] - p[a * 3 + 2];
            // y of (b - a) x (c - a)
            const ny = e0z * e1x - e0x * e1z;
            if (ny * normalYSign < 0) {
                this.indices.push(a, c, b);
                return;
            }
        }
        this.indices.push(a, b, c);
    }

    /** quad a-b-c-d (in order around the face) as two triangles */
    quad(a: V3, b: V3, c: V3, d: V3, normalYSign: -1 | 0 | 1 = 0) {
        const ia = this.vertex(a);
        const ib = this.vertex(b);
        const ic = this.vertex(c);
        const id = this.vertex(d);
        this.triangle(ia, ib, ic, normalYSign);
        this.triangle(ia, ic, id, normalYSign);
    }

    /** subdivided horizontal grid with shared vertices, height given by `heightAt` */
    grid(x0: number, z0: number, x1: number, z1: number, nx: number, nz: number, heightAt: (x: number, z: number) => number) {
        const base = this.positions.length / 3;
        for (let j = 0; j <= nz; j++) {
            for (let i = 0; i <= nx; i++) {
                const x = x0 + ((x1 - x0) * i) / nx;
                const z = z0 + ((z1 - z0) * j) / nz;
                this.vertex([x, heightAt(x, z), z]);
            }
        }
        const row = nx + 1;
        for (let j = 0; j < nz; j++) {
            for (let i = 0; i < nx; i++) {
                const v00 = base + j * row + i;
                const v10 = v00 + 1;
                const v01 = v00 + row;
                const v11 = v01 + 1;
                this.triangle(v00, v01, v10, 1);
                this.triangle(v10, v01, v11, 1);
            }
        }
    }

    /**
     * Box centred at (cx, cz) on the xz plane spanning y in [y0, y1], rotated by `angle`
     * radians around the y axis. The bottom face is included only when `bottom` is set.
     */
    box(cx: number, cz: number, sx: number, sz: number, y0: number, y1: number, angle = 0, bottom = false) {
        const c = Math.cos(angle);
        const s = Math.sin(angle);
        const corner = (lx: number, lz: number, y: number): V3 => [cx + lx * c - lz * s, y, cz + lx * s + lz * c];
        const hx = sx / 2;
        const hz = sz / 2;
        const ring = [
            [-hx, -hz],
            [hx, -hz],
            [hx, hz],
            [-hx, hz],
        ];
        // top
        this.quad(corner(-hx, -hz, y1), corner(hx, -hz, y1), corner(hx, hz, y1), corner(-hx, hz, y1), 1);
        if (bottom) {
            this.quad(corner(-hx, -hz, y0), corner(hx, -hz, y0), corner(hx, hz, y0), corner(-hx, hz, y0), -1);
        }
        // sides
        for (let i = 0; i < 4; i++) {
            const [ax, az] = ring[i];
            const [bx, bz] = ring[(i + 1) % 4];
            this.quad(corner(ax, az, y0), corner(bx, bz, y0), corner(bx, bz, y1), corner(ax, az, y1));
        }
    }

    /**
     * Inclined slab along +x: from x = x0 at height h0 to x = x1 at height h1, z in [z0, z1].
     * Has a top surface and vertical side / end walls down to y = 0.
     */
    ramp(x0: number, x1: number, z0: number, z1: number, h0: number, h1: number) {
        this.quad([x0, h0, z0], [x1, h1, z0], [x1, h1, z1], [x0, h0, z1], 1);
        // sides
        this.quad([x0, 0, z0], [x1, 0, z0], [x1, h1, z0], [x0, h0, z0]);
        this.quad([x0, 0, z1], [x1, 0, z1], [x1, h1, z1], [x0, h0, z1]);
        // high end wall
        this.quad([x1, 0, z0], [x1, 0, z1], [x1, h1, z1], [x1, h1, z0]);
    }

    build(): TestMesh {
        return { positions: this.positions, indices: this.indices };
    }
}

/** 24 x 24 floor (shared vertex grid) with axis aligned, rotated, tall and low boxes on it */
export const createFlatPlaneWithBoxes = (): TestMesh => {
    const m = new MeshBuilder();
    m.grid(-12, -12, 12, 12, 6, 6, () => 0);
    m.box(-6, -6, 3, 2, 0, 1.5);
    m.box(4, -5, 2, 4, 0, 2.5);
    m.box(0, 0, 2.5, 2.5, 0, 1.2, Math.PI / 4);
    m.box(-5, 5, 4, 1.5, 0, 0.3); // low enough to step onto
    m.box(6, 6, 1, 1, 0, 3);
    m.box(7, 0.5, 1.2, 6, 0, 1, 0.3);
    // small pillars in a cluster, giving one region several holes
    m.box(-8, 0, 0.6, 0.6, 0, 2);
    m.box(-6.5, 1.2, 0.6, 0.6, 0, 2);
    m.box(-7.6, 2.6, 0.6, 0.6, 0, 2);
    // a steep plate hovering just above the floor (unwalkable spans within climb of the floor)
    m.quad([2, 0.5, 6], [2.3, 0.9, 6], [2.3, 0.9, 9], [2, 0.5, 9]);
    return m.build();
};

/** floor with a walkable ramp up to a raised platform, and a ramp too steep to walk */
export const createRamp = (): TestMesh => {
    const m = new MeshBuilder();
    m.grid(0, 0, 24, 14, 4, 2, () => 0);
    // ~20 degree ramp to a platform at y = 3
    m.ramp(3, 11.25, 2, 6, 0, 3);
    m.box(13.25, 4, 4, 4, 0, 3);
    // ~60 degree ramp to a pillar
    m.ramp(4, 6, 9, 12, 0, 3.4);
    m.box(7, 10.5, 2, 3, 0, 3.4);
    return m.build();
};

/** floor with a flight of 10 stairs up to a landing */
export const createStairs = (): TestMesh => {
    const m = new MeshBuilder();
    m.grid(0, 0, 16, 12, 2, 2, () => 0);
    const stepHeight = 0.25;
    const stepDepth = 0.5;
    for (let i = 0; i < 10; i++) {
        const x = 3 + i * stepDepth + stepDepth / 2;
        m.box(x, 6, stepDepth, 3, 0, (i + 1) * stepHeight);
    }
    // landing
    m.box(3 + 10 * stepDepth + 1.5, 6, 3, 3, 0, 10 * stepHeight);
    return m.build();
};

/** two levels: a floor and a bridge deck over it, reached by ramps at both ends, held up by pillars */
export const createBridge = (): TestMesh => {
    const m = new MeshBuilder();
    m.grid(0, 0, 20, 20, 4, 4, () => 0);
    const deckY = 3;
    const deckThickness = 0.3;
    // ramps up to the deck at both ends
    m.ramp(0.5, 6, 8.5, 11.5, 0, deckY);
    m.quad([19.5, 0, 8.5], [14, deckY, 8.5], [14, deckY, 11.5], [19.5, 0, 11.5], 1);
    // deck, a thin slab with an underside so the floor below stays walkable
    m.box(10, 10, 8, 3, deckY - deckThickness, deckY, 0, true);
    // pillars under the deck
    m.box(8, 10, 0.6, 0.6, 0, deckY - deckThickness);
    m.box(12, 10, 0.6, 0.6, 0, deckY - deckThickness);
    return m.build();
};

/** rolling terrain on a shared vertex grid, exercises detail mesh sampling */
export const createTerrain = (): TestMesh => {
    const m = new MeshBuilder();
    m.grid(
        -10,
        -10,
        10,
        10,
        24,
        24,
        (x, z) => Math.sin(x * 0.5) * 0.8 + Math.cos(z * 0.4) * 0.6 + Math.sin((x + z) * 0.9) * 0.15,
    );
    m.box(2, -3, 2, 2, -1, 3, 0.5);
    return m.build();
};

/**
 * A helical ramp winding 1.5 turns around a central pillar above a floor:
 * stacked walkable surfaces, curved edges and narrow regions.
 */
export const createSpiral = (): TestMesh => {
    const m = new MeshBuilder();
    m.grid(-8, -8, 8, 8, 4, 4, () => 0);
    m.box(0, 0, 2, 2, 0, 8);
    const segments = 36;
    const turns = 1.5;
    const rise = 4.5;
    const inner = 1;
    const outer = 4;
    const thickness = 0.25;
    for (let i = 0; i < segments; i++) {
        const a0 = (i / segments) * turns * Math.PI * 2;
        const a1 = ((i + 1) / segments) * turns * Math.PI * 2;
        const y0 = 0.4 + (i / segments) * rise;
        const y1 = 0.4 + ((i + 1) / segments) * rise;
        const p = (r: number, a: number, y: number): V3 => [Math.cos(a) * r, y, Math.sin(a) * r];
        // top surface and underside
        m.quad(p(inner, a0, y0), p(outer, a0, y0), p(outer, a1, y1), p(inner, a1, y1), 1);
        m.quad(
            p(inner, a0, y0 - thickness),
            p(outer, a0, y0 - thickness),
            p(outer, a1, y1 - thickness),
            p(inner, a1, y1 - thickness),
            -1,
        );
        // outer rim wall
        m.quad(p(outer, a0, y0 - thickness), p(outer, a1, y1 - thickness), p(outer, a1, y1), p(outer, a0, y0));
    }
    return m.build();
};

/**
 * A row of boxes separated by narrow corridors: watershed regions wrap around
 * several boxes, so one region gets multiple holes merged into its outline.
 */
export const createCorridors = (): TestMesh => {
    const m = new MeshBuilder();
    const gap = 1.6;
    const boxWidth = 3.2;
    const boxDepth = 2.8;
    const boxes = 3;
    const width = boxes * boxWidth + (boxes + 1) * gap;
    const depth = boxDepth + 2 * gap;
    m.grid(0, 0, width, depth, 3, 1, () => 0);
    for (let k = 0; k < boxes; k++) {
        const x = gap + k * (boxWidth + gap) + boxWidth / 2;
        m.box(x, gap + boxDepth / 2, boxWidth, boxDepth, 0, 2);
    }
    return m.build();
};

export const testMeshes = {
    flatPlaneWithBoxes: createFlatPlaneWithBoxes,
    ramp: createRamp,
    stairs: createStairs,
    bridge: createBridge,
    terrain: createTerrain,
    spiral: createSpiral,
    corridors: createCorridors,
};

export type TestMeshName = keyof typeof testMeshes;

/* generation options, same fields as the solo and tiled nav mesh options in navcat-wasm.d.ts */

const cellSize = 0.2;
const cellHeight = 0.2;
const walkableRadiusWorld = 0.4;
const walkableClimbWorld = 0.5;
const walkableHeightWorld = 1.6;
const walkableRadiusVoxels = Math.ceil(walkableRadiusWorld / cellSize);
const walkableClimbVoxels = Math.ceil(walkableClimbWorld / cellHeight);
const walkableHeightVoxels = Math.ceil(walkableHeightWorld / cellHeight);

export const soloOptions = {
    cellSize,
    cellHeight,
    walkableRadiusVoxels,
    walkableRadiusWorld,
    walkableClimbVoxels,
    walkableClimbWorld,
    walkableHeightVoxels,
    walkableHeightWorld,
    walkableSlopeAngleDegrees: 45,
    borderSize: 0,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxSimplificationError: 1.3,
    maxEdgeLength: 12,
    maxVerticesPerPoly: 6,
    detailSampleDistance: cellSize * 6,
    detailSampleMaxError: cellHeight * 1,
};

export type SoloOptions = typeof soloOptions;

const tileSizeVoxels = 32;

export const tiledOptions = {
    ...soloOptions,
    tileSizeVoxels,
    tileSizeWorld: tileSizeVoxels * cellSize,
    borderSize: walkableRadiusVoxels + 3,
};

export type TiledOptions = typeof tiledOptions;
