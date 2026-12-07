// JavaScript wrapper around the C ABI in c_api.cpp. Emitted inside the
// emscripten module scope (--post-js), so the HEAP views, `_malloc` / `_free`
// and the exported `_navcat_*` functions are in scope. HEAP views can be
// replaced when memory grows, so they are always re-read after a wasm call.
//
// Packed layouts shared with c_api.cpp are documented there.

(() => {
    const SCRATCH_BYTES = 1 << 16;
    const AGENT_PARAMS_LENGTH = 20;
    const AGENT_SNAPSHOT_LENGTH = 31;
    const CROWD_CONFIG_LENGTH = 9;
    const FLOW_FIELD_HEADER_LENGTH = 6;
    const FLOW_FIELD_POLY_LENGTH = 6;
    const AREA_LENGTH = 6;
    const AGENT_AREA_HEADER_LENGTH = 8;
    const STAGE_COUNT = 14;
    const PROFILE_LENGTH = 1 + STAGE_COUNT * 3 + 12;
    const TILE_HEADER_LENGTH = 14;

    const AgentState = Object.freeze({ INVALID: 0, WALKING: 1, OFFMESH: 2 });
    const AgentTargetState = Object.freeze({
        NONE: 0,
        FAILED: 1,
        VALID: 2,
        REQUESTING: 3,
        WAITING_FOR_QUEUE: 4,
        WAITING_FOR_PATH: 5,
        VELOCITY: 6,
    });
    const CrowdUpdateFlags = Object.freeze({
        ANTICIPATE_TURNS: 1,
        OBSTACLE_AVOIDANCE: 2,
        SEPARATION: 4,
        OPTIMIZE_VIS: 8,
        OPTIMIZE_TOPO: 16,
        LIQUID: 32,
        ABREAST: 64,
    });
    const CrowdUpdateStage = Object.freeze({
        PATH_VALIDITY: 0,
        TOPOLOGY: 1,
        PATHFINDING: 2,
        SYNC: 3,
        NEIGHBOURS: 4,
        LOCAL_BOUNDARY: 5,
        CORNERS: 6,
        OFFMESH_TRIGGERS: 7,
        STEERING: 8,
        VELOCITY_PLANNING: 9,
        INTEGRATE: 10,
        COLLISIONS: 11,
        CORRIDOR: 12,
        OFFMESH_UPDATE: 13,
        COUNT: 14,
    });
    const StraightPathPointFlags = Object.freeze({ START: 0, END: 1, OFFMESH: 2 });
    const AreaPhase = Object.freeze({ REQUESTED: 0, APPROACHING: 1, SLOT: 2, WAITING: 3 });
    const DEFAULT_OBSTACLE_AVOIDANCE_PARAMS = Object.freeze({
        velBias: 0.4,
        weightDesVel: 2.0,
        weightCurVel: 0.75,
        weightSide: 0.75,
        weightToi: 2.5,
        horizTime: 2.5,
        gridSize: 33,
        adaptiveDivs: 7,
        adaptiveRings: 2,
        adaptiveDepth: 5,
    });

    /* ------------------------------------------------------------ memory */

    // One scratch block for small fixed-size arguments and results:
    // [0, 1024) bytes inputs, [1024, SCRATCH_BYTES) outputs.
    let scratch = 0;
    const scratchIn = () => {
        if (scratch === 0) scratch = _malloc(SCRATCH_BYTES);
        return scratch;
    };
    const scratchOut = () => scratchIn() + 1024;

    const writeF64 = (ptr, values, count) => {
        const heap = HEAPF64;
        const base = ptr >> 3;
        for (let i = 0; i < count; i++) heap[base + i] = +values[i];
    };

    const readVec3 = (ptr) => {
        const heap = HEAPF64;
        const base = ptr >> 3;
        return [heap[base], heap[base + 1], heap[base + 2]];
    };

    const checkVec3 = (value, name) => {
        if (!value || value.length < 3) throw new TypeError(`${name} must have 3 components`);
    };

    /** copies a numeric array into a fresh wasm allocation; free with _free */
    const allocF64 = (values) => {
        const ptr = _malloc(Math.max(8, values.length * 8));
        HEAPF64.set(values instanceof Float64Array ? values : Float64Array.from(values), ptr >> 3);
        return ptr;
    };

    const allocU32 = (values) => {
        const ptr = _malloc(Math.max(4, values.length * 4));
        HEAPU32.set(values instanceof Uint32Array ? values : Uint32Array.from(values), ptr >> 2);
        return ptr;
    };

    const allocI32 = (values) => {
        const ptr = _malloc(Math.max(4, values.length * 4));
        HEAP32.set(values instanceof Int32Array ? values : Int32Array.from(values), ptr >> 2);
        return ptr;
    };

    /** copies `count` doubles from the shared variable-size result buffer */
    const resultF64 = (count) => {
        const ptr = _navcat_result_f64();
        return HEAPF64.slice(ptr >> 3, (ptr >> 3) + count);
    };

    const resultI32 = (count) => {
        const ptr = _navcat_result_i32();
        return HEAP32.slice(ptr >> 2, (ptr >> 2) + count);
    };

    const refOrNull = (value) => (value < 0 ? null : value);

    const readBuildLog = () => {
        const count = _navcat_build_log_count();
        const lines = [];
        for (let i = 0; i < count; i++) lines.push(UTF8ToString(_navcat_build_log_line(i)));
        return lines;
    };

    const assertAlive = (handle, kind) => {
        if (handle._ptr === 0) throw new Error(`${kind} has been destroyed`);
    };

    /* ------------------------------------------------------ query filter */

    class QueryFilter {
        constructor(ptr, id, includeFlags, excludeFlags, owned) {
            this._ptr = ptr;
            this._owned = owned;
            this.id = id;
            this.includeFlags = includeFlags;
            this.excludeFlags = excludeFlags;
        }

        destroy() {
            if (this._owned && this._ptr !== 0) _navcat_filter_destroy(this._ptr);
            if (this._owned) this._ptr = 0;
        }
    }

    const defaultQueryFilter = new QueryFilter(0, 0, 0xffffffff, 0, false);

    const createQueryFilter = (options = {}) => {
        const includeFlags = (options.includeFlags ?? 0xffffffff) >>> 0;
        const excludeFlags = (options.excludeFlags ?? 0) >>> 0;
        let costs = 0;
        if (options.areaCosts) {
            costs = scratchIn();
            const values = new Float64Array(64).fill(1);
            for (let i = 0; i < Math.min(64, options.areaCosts.length); i++) values[i] = options.areaCosts[i];
            writeF64(costs, values, 64);
        }
        const ptr = _navcat_filter_create(includeFlags, excludeFlags, costs);
        return new QueryFilter(ptr, _navcat_filter_id(ptr), includeFlags, excludeFlags, true);
    };

    const filterPtr = (filter) => {
        if (filter === undefined || filter === null) return 0;
        if (!(filter instanceof QueryFilter)) throw new TypeError('queryFilter must come from createQueryFilter()');
        if (filter._owned && filter._ptr === 0) throw new Error('QueryFilter has been destroyed');
        return filter._ptr;
    };

    /* ----------------------------------------------------------- navmesh */

    class NavMesh {
        constructor(ptr) {
            this._ptr = ptr;
        }

        get revision() {
            assertAlive(this, 'NavMesh');
            return _navcat_navmesh_revision(this._ptr);
        }

        get origin() {
            assertAlive(this, 'NavMesh');
            const out = scratchOut();
            _navcat_navmesh_get_layout(this._ptr, out);
            return readVec3(out);
        }

        get tileWidth() {
            assertAlive(this, 'NavMesh');
            const out = scratchOut();
            _navcat_navmesh_get_layout(this._ptr, out);
            return HEAPF64[(out >> 3) + 3];
        }

        get tileHeight() {
            assertAlive(this, 'NavMesh');
            const out = scratchOut();
            _navcat_navmesh_get_layout(this._ptr, out);
            return HEAPF64[(out >> 3) + 4];
        }

        get tileCount() {
            assertAlive(this, 'NavMesh');
            return _navcat_navmesh_tile_count(this._ptr);
        }

        findNearestPoly(center, halfExtents, filter) {
            assertAlive(this, 'NavMesh');
            checkVec3(center, 'center');
            checkVec3(halfExtents, 'halfExtents');
            const input = scratchIn();
            writeF64(input, center, 3);
            writeF64(input + 24, halfExtents, 3);
            const out = scratchOut();
            if (!_navcat_navmesh_find_nearest_poly(this._ptr, input, input + 24, filterPtr(filter), out)) return null;
            const heap = HEAPF64;
            const base = out >> 3;
            return { ref: heap[base], point: [heap[base + 1], heap[base + 2], heap[base + 3]] };
        }

        isValidNodeRef(ref) {
            assertAlive(this, 'NavMesh');
            return _navcat_navmesh_is_valid_ref(this._ptr, ref) !== 0;
        }

        getPolyFlags(ref) {
            assertAlive(this, 'NavMesh');
            const flags = _navcat_navmesh_get_poly_flags(this._ptr, ref);
            return flags < 0 ? null : flags;
        }

        setPolyFlags(ref, flags) {
            assertAlive(this, 'NavMesh');
            return _navcat_navmesh_set_poly_flags(this._ptr, ref, flags >>> 0) !== 0;
        }

        floodFill(startRefs) {
            assertAlive(this, 'NavMesh');
            const refs = allocF64(startRefs);
            try {
                const out = scratchOut();
                _navcat_navmesh_flood_fill(this._ptr, refs, startRefs.length, out);
                const reachableCount = HEAP32[out >> 2];
                const unreachableCount = HEAP32[(out >> 2) + 1];
                const all = resultF64(reachableCount + unreachableCount);
                return {
                    reachable: Array.from(all.subarray(0, reachableCount)),
                    unreachable: Array.from(all.subarray(reachableCount)),
                };
            } finally {
                _free(refs);
            }
        }

        addPolygonTile(input) {
            assertAlive(this, 'NavMesh');
            const polygons = input.polygons;
            const counts = new Int32Array(polygons.length);
            const flags = new Uint32Array(polygons.length);
            const areas = new Int32Array(polygons.length);
            let total = 0;
            for (let i = 0; i < polygons.length; i++) {
                counts[i] = polygons[i].vertices.length;
                flags[i] = polygons[i].flags >>> 0;
                areas[i] = polygons[i].area;
                total += counts[i];
            }
            const verts = new Int32Array(total);
            let offset = 0;
            for (const polygon of polygons) {
                for (let j = 0; j < polygon.vertices.length; j++) verts[offset++] = polygon.vertices[j];
            }

            const params = [
                input.bounds[0],
                input.bounds[1],
                input.bounds[2],
                input.bounds[3],
                input.bounds[4],
                input.bounds[5],
                input.tileX ?? 0,
                input.tileY ?? 0,
                input.tileLayer ?? 0,
                input.borderSize ?? 0,
                input.cellSize,
                input.cellHeight,
                input.walkableHeight,
                input.walkableRadius,
                input.walkableClimb,
            ];

            const positionsPtr = allocF64(input.positions);
            const countsPtr = allocI32(counts);
            const vertsPtr = allocI32(verts);
            const flagsPtr = allocU32(flags);
            const areasPtr = allocI32(areas);
            const paramsPtr = allocF64(params);
            try {
                return _navcat_navmesh_add_polygon_tile(
                    this._ptr,
                    positionsPtr,
                    input.positions.length,
                    countsPtr,
                    vertsPtr,
                    flagsPtr,
                    areasPtr,
                    polygons.length,
                    paramsPtr,
                );
            } finally {
                _free(positionsPtr);
                _free(countsPtr);
                _free(vertsPtr);
                _free(flagsPtr);
                _free(areasPtr);
                _free(paramsPtr);
            }
        }

        removeTile(x, y, layer) {
            assertAlive(this, 'NavMesh');
            return _navcat_navmesh_remove_tile(this._ptr, x, y, layer) !== 0;
        }

        exportGeometry() {
            assertAlive(this, 'NavMesh');
            const tileCount = _navcat_navmesh_tile_ids(this._ptr);
            const ids = resultI32(tileCount);
            const tiles = [];
            for (const id of ids) {
                const header = scratchOut();
                _navcat_tile_header(this._ptr, id, header);
                const h = HEAPF64.slice(header >> 3, (header >> 3) + TILE_HEADER_LENGTH);
                const [vertexCount, polyCount, polyVertCount, detailVertexCount, detailTriangleCount] = h.subarray(9, 14);

                const f64 = (which, count) => {
                    const ptr = _navcat_tile_data(this._ptr, id, which);
                    return HEAPF64.slice(ptr >> 3, (ptr >> 3) + count);
                };
                const i32 = (which, count) => {
                    const ptr = _navcat_tile_data(this._ptr, id, which);
                    return HEAP32.slice(ptr >> 2, (ptr >> 2) + count);
                };

                // NavMeshPoly is { int32 vertBase, int32 vertCount, uint32 flags, int32 area }
                const polys = i32(1, polyCount * 4);
                const polyVertBase = new Int32Array(polyCount);
                const polyVertCountArray = new Int32Array(polyCount);
                const polyFlags = new Uint32Array(polyCount);
                const polyAreas = new Int32Array(polyCount);
                for (let i = 0; i < polyCount; i++) {
                    polyVertBase[i] = polys[i * 4];
                    polyVertCountArray[i] = polys[i * 4 + 1];
                    polyFlags[i] = polys[i * 4 + 2] >>> 0;
                    polyAreas[i] = polys[i * 4 + 3];
                }

                _navcat_tile_poly_refs(this._ptr, id);
                tiles.push({
                    id,
                    tileX: h[0],
                    tileY: h[1],
                    tileLayer: h[2],
                    bounds: h.slice(3, 9),
                    vertices: f64(0, vertexCount * 3),
                    polyVertBase,
                    polyVertCount: polyVertCountArray,
                    polyVerts: i32(2, polyVertCount),
                    polyNeis: i32(3, polyVertCount),
                    polyFlags,
                    polyAreas,
                    polyRefs: resultF64(polyCount),
                    detailMeshes: i32(4, polyCount * 4),
                    detailVertices: f64(5, detailVertexCount * 3),
                    detailTriangles: i32(6, detailTriangleCount * 4),
                });
            }
            return tiles;
        }

        destroy() {
            if (this._ptr !== 0) _navcat_navmesh_destroy(this._ptr);
            this._ptr = 0;
        }
    }

    const createNavMesh = (options = {}) => {
        const navMesh = new NavMesh(_navcat_navmesh_create());
        const origin = options.origin ?? [0, 0, 0];
        _navcat_navmesh_set_layout(navMesh._ptr, origin[0], origin[1], origin[2], options.tileWidth ?? 0, options.tileHeight ?? 0);
        return navMesh;
    };

    const SOLO_OPTION_KEYS = [
        'cellSize',
        'cellHeight',
        'walkableRadiusVoxels',
        'walkableRadiusWorld',
        'walkableClimbVoxels',
        'walkableClimbWorld',
        'walkableHeightVoxels',
        'walkableHeightWorld',
        'walkableSlopeAngleDegrees',
        'borderSize',
        'minRegionArea',
        'mergeRegionArea',
        'maxSimplificationError',
        'maxEdgeLength',
        'maxVerticesPerPoly',
        'detailSampleDistance',
        'detailSampleMaxError',
    ];
    const TILED_OPTION_KEYS = [...SOLO_OPTION_KEYS, 'tileSizeVoxels', 'tileSizeWorld'];

    let lastBuildLog = [];

    const generate = (positions, indices, options, keys, fn) => {
        const values = keys.map((key) => {
            const value = options[key];
            if (typeof value !== 'number') throw new TypeError(`options.${key} must be a number`);
            return value;
        });
        const positionsPtr = allocF64(positions);
        const indicesPtr = allocU32(indices);
        const optionsPtr = allocF64(values);
        try {
            const ptr = fn(positionsPtr, positions.length, indicesPtr, indices.length, optionsPtr);
            lastBuildLog = readBuildLog();
            return ptr === 0 ? null : new NavMesh(ptr);
        } finally {
            _free(positionsPtr);
            _free(indicesPtr);
            _free(optionsPtr);
        }
    };

    const generateSoloNavMesh = (positions, indices, options) =>
        generate(positions, indices, options, SOLO_OPTION_KEYS, _navcat_generate_solo);

    const generateTiledNavMesh = (positions, indices, options) =>
        generate(positions, indices, options, TILED_OPTION_KEYS, _navcat_generate_tiled);

    const mergePositionsAndIndices = (meshes) => {
        const pointers = [];
        try {
            const table = new Float64Array(meshes.length * 4);
            meshes.forEach((mesh, index) => {
                const positionsPtr = allocF64(mesh.positions);
                const indicesPtr = allocU32(mesh.indices);
                pointers.push(positionsPtr, indicesPtr);
                table[index * 4] = positionsPtr;
                table[index * 4 + 1] = mesh.positions.length;
                table[index * 4 + 2] = indicesPtr;
                table[index * 4 + 3] = mesh.indices.length;
            });
            const tablePtr = allocF64(table);
            pointers.push(tablePtr);
            const out = scratchOut();
            _navcat_merge_positions_and_indices(tablePtr, meshes.length, out);
            const positionCount = HEAP32[out >> 2];
            const indexCount = HEAP32[(out >> 2) + 1];
            return [Array.from(resultF64(positionCount)), Array.from(resultI32(indexCount), (value) => value >>> 0)];
        } finally {
            for (const ptr of pointers) _free(ptr);
        }
    };

    /* ------------------------------------------------------------- crowd */

    const writeAgentParams = (ptr, params) => {
        const oa = params.obstacleAvoidance ?? DEFAULT_OBSTACLE_AVOIDANCE_PARAMS;
        const values = [
            params.radius,
            params.height,
            params.maxAcceleration,
            params.maxSpeed,
            params.collisionQueryRange,
            params.pathOptimizationRange ?? Number.NaN,
            params.separationWeight,
            params.updateFlags >>> 0,
            params.obstacleAvoidanceUpdateInterval ?? Number.NaN,
            oa.velBias,
            oa.weightDesVel,
            oa.weightCurVel,
            oa.weightSide,
            oa.weightToi,
            oa.horizTime,
            oa.gridSize,
            oa.adaptiveDivs,
            oa.adaptiveRings,
            oa.adaptiveDepth,
            params.cornerOffset ?? 0,
        ];
        writeF64(ptr, values, AGENT_PARAMS_LENGTH);
    };

    /** crowd property -> index in the config layout */
    const CONFIG_KEYS = {
        maxIterationsPerUpdate: 0,
        maxIterationsPerAgent: 1,
        quickSearchIterations: 2,
        maxObstacleAvoidanceNeighbors: 3,
        maxAvoidanceSamplesPerUpdate: 4,
        maxCollisionIterations: 8,
    };

    class Crowd {
        constructor(ptr) {
            this._ptr = ptr;
        }

        _config() {
            assertAlive(this, 'Crowd');
            const out = scratchOut();
            _navcat_crowd_get_config(this._ptr, out);
            return HEAPF64.slice(out >> 3, (out >> 3) + CROWD_CONFIG_LENGTH);
        }

        _setConfigValue(index, value) {
            const config = this._config();
            config[index] = value;
            const input = scratchIn();
            writeF64(input, config, CROWD_CONFIG_LENGTH);
            _navcat_crowd_set_config(this._ptr, input);
        }

        get agentCount() {
            assertAlive(this, 'Crowd');
            return _navcat_crowd_agent_count(this._ptr);
        }

        addAgent(navMesh, position, params) {
            assertAlive(this, 'Crowd');
            assertAlive(navMesh, 'NavMesh');
            checkVec3(position, 'position');
            const input = scratchIn();
            writeF64(input, position, 3);
            writeAgentParams(input + 24, params);
            return _navcat_crowd_add_agent(this._ptr, navMesh._ptr, input, input + 24, filterPtr(params.queryFilter));
        }

        setAgentParams(id, params) {
            assertAlive(this, 'Crowd');
            const input = scratchIn();
            writeAgentParams(input, params);
            return _navcat_crowd_set_agent_params(this._ptr, id, input, filterPtr(params.queryFilter)) !== 0;
        }

        setAgentPosition(id, position) {
            assertAlive(this, 'Crowd');
            checkVec3(position, 'position');
            const input = scratchIn();
            writeF64(input, position, 3);
            return _navcat_crowd_set_agent_position(this._ptr, id, input) !== 0;
        }

        removeAgent(id) {
            assertAlive(this, 'Crowd');
            return _navcat_crowd_remove_agent(this._ptr, id) !== 0;
        }

        requestMoveTarget(id, targetRef, targetPosition) {
            assertAlive(this, 'Crowd');
            checkVec3(targetPosition, 'targetPosition');
            const input = scratchIn();
            writeF64(input, targetPosition, 3);
            return _navcat_crowd_request_move_target(this._ptr, id, targetRef, input) !== 0;
        }

        requestMoveFlowField(id, targetRef, targetPosition) {
            assertAlive(this, 'Crowd');
            checkVec3(targetPosition, 'targetPosition');
            const input = scratchIn();
            writeF64(input, targetPosition, 3);
            return _navcat_crowd_request_move_flow_field(this._ptr, id, targetRef, input) !== 0;
        }

        get flowFieldCount() {
            assertAlive(this, 'Crowd');
            return _navcat_crowd_flow_field_count(this._ptr);
        }

        requestMoveArea(id, area, options = {}) {
            assertAlive(this, 'Crowd');
            checkVec3(area.center, 'area.center');
            const input = scratchIn();
            writeF64(input, [area.center[0], area.center[1], area.center[2], area.halfWidth, area.halfDepth, area.angle ?? 0], AREA_LENGTH);
            return _navcat_crowd_request_move_area(this._ptr, id, input, options.flowField ? 1 : 0) !== 0;
        }

        getAgentArea(id) {
            assertAlive(this, 'Crowd');
            const out = scratchOut();
            const count = _navcat_crowd_agent_area(this._ptr, id, out);
            if (count < 0) return null;
            const h = HEAPF64.slice(out >> 3, (out >> 3) + AGENT_AREA_HEADER_LENGTH);
            return {
                center: [h[0], h[1], h[2]],
                halfWidth: h[3],
                halfDepth: h[4],
                angle: h[5],
                phase: h[6],
                slot: h[7],
                slots: resultF64(count * 3),
                owners: resultI32(count),
            };
        }

        requestMoveVelocity(id, velocity) {
            assertAlive(this, 'Crowd');
            checkVec3(velocity, 'velocity');
            const input = scratchIn();
            writeF64(input, velocity, 3);
            return _navcat_crowd_request_move_velocity(this._ptr, id, input) !== 0;
        }

        resetMoveTarget(id) {
            assertAlive(this, 'Crowd');
            return _navcat_crowd_reset_move_target(this._ptr, id) !== 0;
        }

        update(navMesh, deltaTime) {
            assertAlive(this, 'Crowd');
            assertAlive(navMesh, 'NavMesh');
            _navcat_crowd_update(this._ptr, navMesh._ptr, deltaTime);
        }

        isAgentAtTarget(id, threshold) {
            assertAlive(this, 'Crowd');
            return _navcat_crowd_is_agent_at_target(this._ptr, id, threshold) !== 0;
        }

        getAgent(id) {
            assertAlive(this, 'Crowd');
            const out = scratchOut();
            if (!_navcat_crowd_get_agent(this._ptr, id, out)) return null;
            const s = HEAPF64.slice(out >> 3, (out >> 3) + AGENT_SNAPSHOT_LENGTH);
            return {
                id: s[0],
                position: [s[1], s[2], s[3]],
                velocity: [s[4], s[5], s[6]],
                desiredVelocity: [s[7], s[8], s[9]],
                newVelocity: [s[10], s[11], s[12]],
                displacement: [s[13], s[14], s[15]],
                targetPosition: [s[16], s[17], s[18]],
                desiredSpeed: s[19],
                radius: s[20],
                maxSpeed: s[21],
                state: s[22],
                targetState: s[23],
                targetRef: s[25] !== 0 ? null : s[24],
                targetReplan: s[26] !== 0,
                targetPathIsPartial: s[27] !== 0,
                targetReached: s[28] !== 0,
                targetPathfindingTime: s[29],
                topologyOptTime: s[30],
            };
        }

        getAgentIds() {
            assertAlive(this, 'Crowd');
            const count = _navcat_crowd_agent_ids(this._ptr);
            return Array.from(resultI32(count));
        }

        getAgentPath(id) {
            assertAlive(this, 'Crowd');
            const count = _navcat_crowd_agent_path(this._ptr, id);
            return Array.from(resultF64(count));
        }

        getAgentCorners(id) {
            assertAlive(this, 'Crowd');
            const count = _navcat_crowd_agent_corners(this._ptr, id);
            const data = resultF64(count * 5);
            const corners = [];
            for (let i = 0; i < count; i++) {
                const o = i * 5;
                corners.push({ position: [data[o], data[o + 1], data[o + 2]], flags: data[o + 3], ref: refOrNull(data[o + 4]) });
            }
            return corners;
        }

        getAgentNeighbors(id) {
            assertAlive(this, 'Crowd');
            const count = _navcat_crowd_agent_neighbors(this._ptr, id);
            const data = resultF64(count * 2);
            const neighbors = [];
            for (let i = 0; i < count; i++) neighbors.push({ agentId: data[i * 2], dist: data[i * 2 + 1] });
            return neighbors;
        }

        getAgentFlowField(id) {
            assertAlive(this, 'Crowd');
            const out = scratchOut();
            const count = _navcat_crowd_agent_flow_field(this._ptr, id, out);
            if (count < 0) return null;
            const h = HEAPF64.slice(out >> 3, (out >> 3) + FLOW_FIELD_HEADER_LENGTH);
            const data = resultF64(count * FLOW_FIELD_POLY_LENGTH);
            const polyRefs = new Float64Array(count);
            const costs = new Float64Array(count);
            const nextRefs = new Float64Array(count);
            const exits = new Float64Array(count * 3);
            for (let i = 0; i < count; i++) {
                const o = i * FLOW_FIELD_POLY_LENGTH;
                polyRefs[i] = data[o];
                costs[i] = data[o + 1];
                nextRefs[i] = data[o + 2];
                exits[i * 3] = data[o + 3];
                exits[i * 3 + 1] = data[o + 4];
                exits[i * 3 + 2] = data[o + 5];
            }
            return {
                targetRef: h[0],
                targetPosition: [h[1], h[2], h[3]],
                revision: h[4],
                bakeMs: h[5],
                polyRefs,
                costs,
                nextRefs,
                exits,
            };
        }

        copyPositions(out, outIds) {
            assertAlive(this, 'Crowd');
            const count = _navcat_crowd_copy_positions(this._ptr);
            const positionsPtr = _navcat_result_f64();
            const positions = HEAPF64.subarray(positionsPtr >> 3, (positionsPtr >> 3) + count * 3);
            if (out.length < count * 3) throw new RangeError(`copyPositions needs an output of length ${count * 3}`);
            out.set(positions);
            if (outIds) {
                if (outIds.length < count) throw new RangeError(`copyPositions needs an id output of length ${count}`);
                const idsPtr = _navcat_result_i32();
                outIds.set(HEAP32.subarray(idsPtr >> 2, (idsPtr >> 2) + count));
            }
            return count;
        }

        setProfileEnabled(enabled) {
            assertAlive(this, 'Crowd');
            _navcat_crowd_set_profile_enabled(this._ptr, enabled ? 1 : 0);
        }

        resetProfile() {
            assertAlive(this, 'Crowd');
            _navcat_crowd_reset_profile(this._ptr);
        }

        getProfile() {
            assertAlive(this, 'Crowd');
            const out = scratchOut();
            _navcat_crowd_get_profile(this._ptr, out);
            const p = HEAPF64.slice(out >> 3, (out >> 3) + PROFILE_LENGTH);
            const counters = p.subarray(1 + STAGE_COUNT * 3);
            return {
                frameCount: p[0],
                totalMs: p.slice(1, 1 + STAGE_COUNT),
                lastMs: p.slice(1 + STAGE_COUNT, 1 + STAGE_COUNT * 2),
                calls: Uint32Array.from(p.subarray(1 + STAGE_COUNT * 2, 1 + STAGE_COUNT * 3)),
                totalAvoidanceSamples: counters[0],
                lastAvoidanceSamples: counters[1],
                totalAvoidanceCircles: counters[2],
                lastAvoidanceCircles: counters[3],
                totalAvoidanceSegments: counters[4],
                lastAvoidanceSegments: counters[5],
                totalGridRebuilds: counters[6],
                lastGridRebuilds: counters[7],
                totalGridCandidateChecks: counters[8],
                lastGridCandidateChecks: counters[9],
                totalGridAcceptedNeighbors: counters[10],
                lastGridAcceptedNeighbors: counters[11],
            };
        }

        destroy() {
            if (this._ptr !== 0) _navcat_crowd_destroy(this._ptr);
            this._ptr = 0;
        }
    }

    for (const [key, index] of Object.entries(CONFIG_KEYS)) {
        Object.defineProperty(Crowd.prototype, key, {
            get() {
                return this._config()[index];
            },
            set(value) {
                this._setConfigValue(index, value);
            },
        });
    }

    const createCrowd = (maxAgentRadius, options = {}) => {
        const crowd = new Crowd(_navcat_crowd_create(maxAgentRadius));
        const config = crowd._config();
        for (const [key, index] of Object.entries(CONFIG_KEYS)) {
            if (options[key] !== undefined) config[index] = options[key];
        }
        if (options.agentPlacementHalfExtents) {
            config[5] = options.agentPlacementHalfExtents[0];
            config[6] = options.agentPlacementHalfExtents[1];
            config[7] = options.agentPlacementHalfExtents[2];
        }
        const input = scratchIn();
        writeF64(input, config, CROWD_CONFIG_LENGTH);
        _navcat_crowd_set_config(crowd._ptr, input);
        return crowd;
    };

    /* ------------------------------------------------------------ module */

    Object.assign(Module, {
        AgentState,
        AgentTargetState,
        CrowdUpdateFlags,
        CrowdUpdateStage,
        StraightPathPointFlags,
        AreaPhase,
        DEFAULT_OBSTACLE_AVOIDANCE_PARAMS,
        INVALID_NODE_REF: -1,
        defaultQueryFilter,
        createNavMesh,
        createQueryFilter,
        generateSoloNavMesh,
        generateTiledNavMesh,
        mergePositionsAndIndices,
        createCrowd,
    });
    Object.defineProperty(Module, 'lastBuildLog', { get: () => lastBuildLog.slice() });
})();
