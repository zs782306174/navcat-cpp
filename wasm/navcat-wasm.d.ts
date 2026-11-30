
export type Vec3 = ArrayLike<number>;
export type Box3 = ArrayLike<number>;

/** Node references are 52 bit integers carried as numbers. -1 means none. */
export type NodeRef = number;

export interface SoloNavMeshOptions {
    cellSize: number;
    cellHeight: number;
    walkableRadiusVoxels: number;
    walkableRadiusWorld: number;
    walkableClimbVoxels: number;
    walkableClimbWorld: number;
    walkableHeightVoxels: number;
    walkableHeightWorld: number;
    walkableSlopeAngleDegrees: number;
    borderSize: number;
    minRegionArea: number;
    mergeRegionArea: number;
    maxSimplificationError: number;
    maxEdgeLength: number;
    maxVerticesPerPoly: number;
    detailSampleDistance: number;
    detailSampleMaxError: number;
}

export interface TiledNavMeshOptions extends SoloNavMeshOptions {
    tileSizeVoxels: number;
    tileSizeWorld: number;
}

export interface QueryFilterOptions {
    /** @default 0xffffffff */
    includeFlags?: number;
    /** @default 0 */
    excludeFlags?: number;
    /** up to 64 cost multipliers indexed by area id. When given, path cost is distance * areaCosts[area]. */
    areaCosts?: ArrayLike<number>;
}

export interface QueryFilter {
    /** identity used by crowd caches; 0 is the default filter */
    readonly id: number;
    readonly includeFlags: number;
    readonly excludeFlags: number;
    destroy(): void;
}

export interface ExternalPolygon {
    /** indices into `positions` (vertex index, not float index) */
    vertices: ArrayLike<number>;
    flags: number;
    area: number;
}

/** A tile built from external polygons, like polygonsToNavMeshTilePolys + polysToTileDetailMesh + buildTile. */
export interface PolygonTileInput {
    positions: ArrayLike<number>;
    polygons: ExternalPolygon[];
    bounds: Box3;
    tileX?: number;
    tileY?: number;
    tileLayer?: number;
    /** @default 0 */
    borderSize?: number;
    cellSize: number;
    cellHeight: number;
    walkableHeight: number;
    walkableRadius: number;
    walkableClimb: number;
}

export interface NearestPoly {
    ref: NodeRef;
    point: [number, number, number];
}

export interface NavMeshTileGeometry {
    id: number;
    tileX: number;
    tileY: number;
    tileLayer: number;
    bounds: Float64Array;
    /** xyz per vertex */
    vertices: Float64Array;
    /** per poly: vertex offset and count into polyVerts / polyNeis */
    polyVertBase: Int32Array;
    polyVertCount: Int32Array;
    polyVerts: Int32Array;
    polyNeis: Int32Array;
    polyFlags: Uint32Array;
    polyAreas: Int32Array;
    polyRefs: Float64Array;
    /** per poly: verticesBase, trianglesBase, verticesCount, trianglesCount */
    detailMeshes: Int32Array;
    detailVertices: Float64Array;
    /** 4 per triangle: 3 vertex indices + edge flags */
    detailTriangles: Int32Array;
}

export interface NavMesh {
    /** incremented on tile and poly flag changes */
    readonly revision: number;
    readonly origin: [number, number, number];
    readonly tileWidth: number;
    readonly tileHeight: number;
    readonly tileCount: number;

    findNearestPoly(center: Vec3, halfExtents: Vec3, filter?: QueryFilter): NearestPoly | null;
    isValidNodeRef(ref: NodeRef): boolean;
    getPolyFlags(ref: NodeRef): number | null;
    /** returns false for an invalid ref */
    setPolyFlags(ref: NodeRef, flags: number): boolean;
    floodFill(startRefs: ArrayLike<NodeRef>): { reachable: NodeRef[]; unreachable: NodeRef[] };
    /** adds (or replaces) a tile built from external polygons, returns the tile id */
    addPolygonTile(input: PolygonTileInput): number;
    removeTile(x: number, y: number, layer: number): boolean;
    exportGeometry(): NavMeshTileGeometry[];
    destroy(): void;
}

export interface ObstacleAvoidanceParams {
    velBias: number;
    weightDesVel: number;
    weightCurVel: number;
    weightSide: number;
    weightToi: number;
    horizTime: number;
    gridSize: number;
    adaptiveDivs: number;
    adaptiveRings: number;
    adaptiveDepth: number;
}

export interface AgentParams {
    radius: number;
    height: number;
    maxAcceleration: number;
    maxSpeed: number;
    collisionQueryRange: number;
    /** @default radius * 30 */
    pathOptimizationRange?: number;
    separationWeight: number;
    /**
     * Pushes path corners this far to the outer side of each turn (world units), e.g. half the
     * width of a group walking together, so the group clears the inner corner. Passages narrower
     * than 2 * cornerOffset are walked on their centreline. @default 0 (shortest path corners)
     */
    cornerOffset?: number;
    /** CrowdUpdateFlags */
    updateFlags: number;
    /** @default the module's defaultQueryFilter */
    queryFilter?: QueryFilter;
    /** @default DEFAULT_OBSTACLE_AVOIDANCE_PARAMS */
    obstacleAvoidance?: ObstacleAvoidanceParams;
    /**
     * frames between obstacle-avoidance solves; agents keep their last avoidance velocity in between,
     * and are staggered by id so each frame solves about 1/interval of them @default 1
     */
    obstacleAvoidanceUpdateInterval?: number;
}

export interface CrowdOptions {
    /** @default 600 */
    maxIterationsPerUpdate?: number;
    /** @default 200 */
    maxIterationsPerAgent?: number;
    /** @default 20 */
    quickSearchIterations?: number;
    /**
     * nearest agents (within collisionQueryRange) kept per agent: the obstacle-avoidance circles,
     * the agents SEPARATION pushes away from, and what getAgentNeighbors returns @default 6
     */
    maxObstacleAvoidanceNeighbors?: number;
    /** @default Infinity */
    maxAvoidanceSamplesPerUpdate?: number;
    /**
     * passes over the overlapping agent pairs per update, stopping early once none overlap; dense
     * crowds need ~24 to separate within one update, fewer leave the rest to later updates @default 8
     */
    maxCollisionIterations?: number;
    /** @default [maxAgentRadius, maxAgentRadius, maxAgentRadius] */
    agentPlacementHalfExtents?: Vec3;
}

export interface AgentSnapshot {
    id: number;
    position: [number, number, number];
    velocity: [number, number, number];
    desiredVelocity: [number, number, number];
    newVelocity: [number, number, number];
    displacement: [number, number, number];
    targetPosition: [number, number, number];
    desiredSpeed: number;
    radius: number;
    maxSpeed: number;
    /** AgentState */
    state: number;
    /** AgentTargetState */
    targetState: number;
    /** null after resetMoveTarget or a lost target, -1 for velocity requests */
    targetRef: NodeRef | null;
    targetReplan: boolean;
    targetPathIsPartial: boolean;
    targetReached: boolean;
    targetPathfindingTime: number;
    topologyOptTime: number;
}

export interface StraightPathPoint {
    position: [number, number, number];
    /** StraightPathPointFlags */
    flags: number;
    ref: NodeRef | null;
}

export interface CrowdUpdateProfile {
    frameCount: number;
    /** indexed by CrowdUpdateStage */
    totalMs: Float64Array;
    lastMs: Float64Array;
    calls: Uint32Array;
    totalAvoidanceSamples: number;
    lastAvoidanceSamples: number;
    totalAvoidanceCircles: number;
    lastAvoidanceCircles: number;
    totalAvoidanceSegments: number;
    lastAvoidanceSegments: number;
    totalGridRebuilds: number;
    lastGridRebuilds: number;
    totalGridCandidateChecks: number;
    lastGridCandidateChecks: number;
    totalGridAcceptedNeighbors: number;
    lastGridAcceptedNeighbors: number;
}

export interface Crowd {
    readonly agentCount: number;
    maxIterationsPerUpdate: number;
    maxIterationsPerAgent: number;
    quickSearchIterations: number;
    maxObstacleAvoidanceNeighbors: number;
    maxAvoidanceSamplesPerUpdate: number;
    maxCollisionIterations: number;

    addAgent(navMesh: NavMesh, position: Vec3, params: AgentParams): number;
    /** replaces the agent's parameters, like editing Agent fields between updates */
    setAgentParams(id: number, params: AgentParams): boolean;
    /** teleports the agent, like writing agent.position between updates */
    setAgentPosition(id: number, position: Vec3): boolean;
    removeAgent(id: number): boolean;
    requestMoveTarget(id: number, targetRef: NodeRef, targetPosition: Vec3): boolean;
    requestMoveVelocity(id: number, velocity: Vec3): boolean;
    resetMoveTarget(id: number): boolean;
    update(navMesh: NavMesh, deltaTime: number): void;
    isAgentAtTarget(id: number, threshold: number): boolean;

    getAgent(id: number): AgentSnapshot | null;
    /** agent ids in ascending order */
    getAgentIds(): number[];
    getAgentPath(id: number): NodeRef[];
    getAgentCorners(id: number): StraightPathPoint[];
    /** the nearest maxObstacleAvoidanceNeighbors agents (dist is squared), as of the agent's last planning update */
    getAgentNeighbors(id: number): { agentId: number; dist: number }[];
    /**
     * Writes xyz per agent into `out` (grown if too small) in dense slot order and
     * the matching ids into `outIds` when given. Returns the agent count.
     */
    copyPositions(out: Float32Array | Float64Array, outIds?: Int32Array): number;

    setProfileEnabled(enabled: boolean): void;
    resetProfile(): void;
    getProfile(): CrowdUpdateProfile;
    destroy(): void;
}

export interface NavcatWasm {
    readonly AgentState: { readonly INVALID: 0; readonly WALKING: 1; readonly OFFMESH: 2 };
    readonly AgentTargetState: {
        readonly NONE: 0;
        readonly FAILED: 1;
        readonly VALID: 2;
        readonly REQUESTING: 3;
        readonly WAITING_FOR_QUEUE: 4;
        readonly WAITING_FOR_PATH: 5;
        readonly VELOCITY: 6;
    };
    readonly CrowdUpdateFlags: {
        readonly ANTICIPATE_TURNS: 1;
        readonly OBSTACLE_AVOIDANCE: 2;
        readonly SEPARATION: 4;
        readonly OPTIMIZE_VIS: 8;
        readonly OPTIMIZE_TOPO: 16;
    };
    readonly CrowdUpdateStage: {
        readonly PATH_VALIDITY: 0;
        readonly TOPOLOGY: 1;
        readonly PATHFINDING: 2;
        readonly SYNC: 3;
        readonly NEIGHBOURS: 4;
        readonly LOCAL_BOUNDARY: 5;
        readonly CORNERS: 6;
        readonly OFFMESH_TRIGGERS: 7;
        readonly STEERING: 8;
        readonly VELOCITY_PLANNING: 9;
        readonly INTEGRATE: 10;
        readonly COLLISIONS: 11;
        readonly CORRIDOR: 12;
        readonly OFFMESH_UPDATE: 13;
        readonly COUNT: 14;
    };
    readonly StraightPathPointFlags: { readonly START: 0; readonly END: 1; readonly OFFMESH: 2 };
    readonly DEFAULT_OBSTACLE_AVOIDANCE_PARAMS: Readonly<ObstacleAvoidanceParams>;
    readonly INVALID_NODE_REF: -1;

    /** include all flags, distance cost (id 0, owned by the module) */
    readonly defaultQueryFilter: QueryFilter;
    /** log of the last generateSoloNavMesh / generateTiledNavMesh call */
    readonly lastBuildLog: string[];

    /** an empty navmesh, for addPolygonTile */
    createNavMesh(options?: { origin?: Vec3; tileWidth?: number; tileHeight?: number }): NavMesh;
    createQueryFilter(options?: QueryFilterOptions): QueryFilter;
    /** returns null when generation fails, see lastBuildLog */
    generateSoloNavMesh(positions: ArrayLike<number>, indices: ArrayLike<number>, options: SoloNavMeshOptions): NavMesh | null;
    generateTiledNavMesh(positions: ArrayLike<number>, indices: ArrayLike<number>, options: TiledNavMeshOptions): NavMesh | null;
    mergePositionsAndIndices(meshes: { positions: ArrayLike<number>; indices: ArrayLike<number> }[]): [number[], number[]];
    createCrowd(maxAgentRadius: number, options?: CrowdOptions): Crowd;
}

export interface NavcatWasmOptions {
    /** maps 'navcat-wasm.wasm' to the URL / path to load, e.g. a CDN or bundler asset URL */
    locateFile?(path: string, scriptDirectory: string): string;
    /** the .wasm bytes, when they are already loaded (skips the fetch) */
    wasmBinary?: ArrayBuffer | Uint8Array;
    [key: string]: unknown;
}

declare function createNavcatWasm(options?: NavcatWasmOptions): Promise<NavcatWasm>;

export default createNavcatWasm;
