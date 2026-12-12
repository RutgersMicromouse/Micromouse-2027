
const status = document.getElementById("status");
const checkpointLog = document.getElementById("checkpoint-log");
const debugLog = document.getElementById("debug-log");
const botPosition = document.getElementById("bot-position");
const botAngle = document.getElementById("bot-angle");
const botHeading = document.getElementById("bot-heading");
const botNodeId = document.getElementById("bot-node-id");
const headingNames = ["North", "East", "South", "West"];
const sensorReadouts = {
    left: {
        current: document.getElementById("left-sensor-value"),
        average: document.getElementById("left-sensor-average"),
        values: []
    },
    front: {
        current: document.getElementById("front-sensor-value"),
        average: document.getElementById("front-sensor-average"),
        values: []
    },
    right: {
        current: document.getElementById("right-sensor-value"),
        average: document.getElementById("right-sensor-average"),
        values: []
    }
};

function updateSensorReadout(name, rawValue) {
    const sensor = sensorReadouts[name.toLowerCase()];
    const value = Number(rawValue);

    if (!sensor || !Number.isFinite(value)) {
        return false;
    }

    sensor.values.push(value);
    if (sensor.values.length > 10) {
        sensor.values.shift();
    }

    const average = sensor.values.reduce((sum, sample) => sum + sample, 0) / sensor.values.length;
    sensor.current.textContent = rawValue;
    sensor.average.textContent = String(Math.round(average / 5) * 5);
    return true;
}

const logDisplays = document.querySelectorAll(".log-display");

let lineCursor = 0;
let lastLogId = 0;
let dashboardConnected = false;
let pollInFlight = false;

const pidInputs = {
    Kp_dist: "kp-dist",
    Ki_dist: "ki-dist",
    Kd_dist: "kd-dist",
    Kp_angle: "kp-angle",
    Ki_angle: "ki-angle",
    Kd_angle: "kd-angle",
    Kp_lat: "kp-lat",
    Kd_lat: "kd-lat",
    Kp_wall: "kp-wall",
    Kd_wall: "kd-wall"
};

function applyDashboardLine(message) {
    const graphFields = message.split(",");

    if (graphFields[0] === "PID_STATE") {
        for (let i = 1; i + 1 < graphFields.length; i += 2) {
            const input = document.getElementById(pidInputs[graphFields[i]] || "");
            if (!input || document.activeElement === input) continue;
            input.value = graphFields[i + 1];
        }
        return;
    }

    if (graphFields[0] === "BOT_STATE" && graphFields.length === 6) {
        const [x, y, angle, heading, nodeId] = graphFields.slice(1).map(Number);
        if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(angle) &&
            Number.isInteger(heading) && Number.isInteger(nodeId)) {
            botPosition.textContent = `(${x}, ${y})`;
            botAngle.textContent = `${angle.toFixed(1)}°`;
            botHeading.textContent = headingNames[heading] || `Unknown (${heading})`;
            botNodeId.textContent = String(nodeId);
            return;
        }
    }

    if (graphFields[0] === "GRAPH_RESET" && graphFields.length === 1) {
        graphNodes.length = 0;
        graphEdges.length = 0;
        showingExampleGraph = false;
        updateNodeSelectors();
        renderGraph();
        graphStatus.textContent = "Bot started a new exploration run.";
        return;
    }

    if (graphFields[0] === "GRAPH_NODE" && graphFields.length === 4) {
        const [id, x, y] = graphFields.slice(1).map(Number);
        if (Number.isInteger(id) && Number.isFinite(x) && Number.isFinite(y)) {
            if (showingExampleGraph) {
                graphNodes.length = 0;
                graphEdges.length = 0;
                showingExampleGraph = false;
            }
            const existingNode = graphNodes.find(node => node.id === id);
            if (existingNode) {
                existingNode.x = x;
                existingNode.y = y;
            } else {
                graphNodes.push({ id, x, y });
            }
            updateNodeSelectors();
            renderGraph();
            graphStatus.textContent = `Received node ${id} at (${x}, ${y}) from the bot.`;
            return;
        }
    }

    if (graphFields[0] === "GRAPH_EDGE" && (graphFields.length === 3 || graphFields.length === 4)) {
        const [from, to] = graphFields.slice(1, 3).map(Number);
        const cost = graphFields.length === 4 ? Number(graphFields[3]) : null;
        if (Number.isInteger(from) && Number.isInteger(to) &&
            (cost === null || Number.isFinite(cost))) {
            const existingEdge = graphEdges.find(edge => edge.from === from && edge.to === to);
            if (existingEdge) {
                existingEdge.cost = cost;
            } else {
                graphEdges.push({ from, to, cost });
            }
            renderGraph();
            graphStatus.textContent = `Received edge ${from} → ${to} with cost ${formatCost(cost)} from the bot.`;
            return;
        }
    }

    const index = message.indexOf('|');

    if (index !== -1) {
        const first = message.substring(0, index).trim();
        const second = message.substring(index + 1).trim();
        if (updateSensorReadout(first, second)) {
            return;
        }
    }

    const debug = message.startsWith("DBG ");
    const log = debug ? debugLog : checkpointLog;
    const waiting = debug ? "Waiting for debug data..." : "Waiting for robot data...";
    if (log.textContent === waiting) {
        log.textContent = "";
    }
    log.textContent += (debug ? message.slice(4) : message) + "\n";
    log.scrollTop = log.scrollHeight;
}

async function pollDashboard() {
    if (pollInFlight) return;
    pollInFlight = true;
    try {
        const response = await fetch(`/lines?after=${lineCursor}`, { cache: "no-store" });
        if (!response.ok) throw new Error("status");
        const text = await response.text();
        dashboardConnected = true;
        status.textContent = "Dashboard connected";
        status.style.color = "#4ade80";
        for (const row of text.split("\n")) {
            if (!row) continue;
            if (row.startsWith("#")) {
                const next = Number(row.slice(1));
                if (Number.isFinite(next) && next > lineCursor) lineCursor = next;
                continue;
            }
            if (row.startsWith("@")) {
                const space = row.indexOf(" ");
                const id = Number(row.slice(1, space));
                if (space > 1 && Number.isFinite(id)) {
                    if (id <= lastLogId) continue;
                    lastLogId = id;
                    applyDashboardLine(row.slice(space + 1));
                    continue;
                }
            }
            applyDashboardLine(row);
        }
    } catch (err) {
        dashboardConnected = false;
        status.textContent = "Dashboard disconnected";
        status.style.color = "#f87171";
    } finally {
        pollInFlight = false;
    }
}

setInterval(pollDashboard, 200);
pollDashboard();

logDisplays.forEach(logDisplay => {
    logDisplay.querySelector('.clear').addEventListener("click", () => {
        logDisplay.querySelector('.log').textContent = "";
    })
})

const graphNodes = [];
const graphEdges = [];
const graphSvg = document.getElementById("maze-graph");
const graphStatus = document.getElementById("graph-status");
const graphCanvas = graphSvg.parentElement;
const graphZoomLevel = document.getElementById("graph-zoom-level");
const edgeFrom = document.getElementById("edge-from");
const edgeTo = document.getElementById("edge-to");
const addEdgeButton = document.getElementById("add-edge");
const loadExampleButton = document.getElementById("load-example");
const clearGraphButton = document.getElementById("clear-graph");
const svgNamespace = "http://www.w3.org/2000/svg";
const mazeCells = 16;
const nodeRadius = 18;
const edgeClearance = nodeRadius * 1.5 + 2;
const graphPadding = 56;
const graphCellSpacing = 72;
const edgeGap = 20;
let graphLayout = { originX: graphPadding, originY: graphPadding, size: 0 };
let showingExampleGraph = false;
let graphZoom = 1;
let graphAutoFit = true;
let graphPan = null;
let graphOffsetX = 0;
let graphOffsetY = 0;

document.getElementById("graph-zoom-in").addEventListener("click", () => {
    zoomGraphAt(1.25, graphCanvas.clientWidth / 2, graphCanvas.clientHeight / 2);
});

document.getElementById("graph-zoom-out").addEventListener("click", () => {
    zoomGraphAt(0.8, graphCanvas.clientWidth / 2, graphCanvas.clientHeight / 2);
});

document.getElementById("graph-zoom-reset").addEventListener("click", () => {
    graphAutoFit = true;
    fitGraphToCanvas();
});

graphCanvas.addEventListener("wheel", (event) => {
    event.preventDefault();
    const bounds = graphCanvas.getBoundingClientRect();
    const pointerX = event.clientX - bounds.left;
    const pointerY = event.clientY - bounds.top;
    zoomGraphAt(event.deltaY < 0 ? 1.1 : 1 / 1.1, pointerX, pointerY);
}, { passive: false });

let graphPinch = null;
let touchPan = null;

function canvasPoint(clientX, clientY) {
    const bounds = graphCanvas.getBoundingClientRect();
    return {
        x: clientX - bounds.left,
        y: clientY - bounds.top
    };
}

function pinchFromPoints(first, second) {
    return {
        x: (first.x + second.x) / 2,
        y: (first.y + second.y) / 2,
        dist: Math.hypot(first.x - second.x, first.y - second.y)
    };
}

function touchPoints(touches) {
    return [...touches].slice(0, 2).map(touch => canvasPoint(touch.clientX, touch.clientY));
}

function startTouchPan(point) {
    graphPinch = null;
    graphAutoFit = false;
    touchPan = {
        x: point.x,
        y: point.y,
        offsetX: graphOffsetX,
        offsetY: graphOffsetY
    };
    graphCanvas.classList.add("is-panning");
}

function clearTouchGesture() {
    graphPinch = null;
    touchPan = null;
    graphCanvas.classList.remove("is-panning");
}

graphCanvas.addEventListener("pointerdown", (event) => {
    if (event.pointerType !== "mouse" || event.button !== 0) {
        return;
    }

    graphAutoFit = false;
    graphPan = {
        pointerId: event.pointerId,
        x: event.clientX,
        y: event.clientY,
        offsetX: graphOffsetX,
        offsetY: graphOffsetY
    };
    graphCanvas.classList.add("is-panning");
    graphCanvas.setPointerCapture(event.pointerId);
    event.preventDefault();
});

graphCanvas.addEventListener("pointermove", (event) => {
    if (!graphPan || graphPan.pointerId !== event.pointerId) {
        return;
    }

    graphOffsetX = graphPan.offsetX + (event.clientX - graphPan.x);
    graphOffsetY = graphPan.offsetY + (event.clientY - graphPan.y);
    applyGraphZoom();
});

function finishGraphPan(event) {
    if (!graphPan || graphPan.pointerId !== event.pointerId) {
        return;
    }

    graphPan = null;
    graphCanvas.classList.remove("is-panning");
    if (graphCanvas.hasPointerCapture(event.pointerId)) {
        graphCanvas.releasePointerCapture(event.pointerId);
    }
}

graphCanvas.addEventListener("pointerup", finishGraphPan);
graphCanvas.addEventListener("pointercancel", finishGraphPan);
graphCanvas.addEventListener("lostpointercapture", finishGraphPan);

graphCanvas.addEventListener("touchstart", (event) => {
    event.preventDefault();
    const points = touchPoints(event.touches);
    if (points.length >= 2) {
        touchPan = null;
        graphCanvas.classList.remove("is-panning");
        graphPinch = pinchFromPoints(points[0], points[1]);
        graphAutoFit = false;
        return;
    }
    if (points.length === 1) {
        startTouchPan(points[0]);
    }
}, { passive: false });

graphCanvas.addEventListener("touchmove", (event) => {
    event.preventDefault();
    const points = touchPoints(event.touches);
    if (points.length >= 2) {
        const next = pinchFromPoints(points[0], points[1]);
        if (graphPinch && graphPinch.dist > 0 && next.dist > 0) {
            const contentX = (graphPinch.x - graphOffsetX) / graphZoom;
            const contentY = (graphPinch.y - graphOffsetY) / graphZoom;
            setGraphView(
                graphZoom * (next.dist / graphPinch.dist),
                contentX,
                contentY,
                next.x,
                next.y
            );
        }
        graphPinch = next;
        touchPan = null;
        graphCanvas.classList.remove("is-panning");
        return;
    }

    if (points.length === 1 && touchPan) {
        graphOffsetX = touchPan.offsetX + (points[0].x - touchPan.x);
        graphOffsetY = touchPan.offsetY + (points[0].y - touchPan.y);
        applyGraphZoom();
    }
}, { passive: false });

function finishTouchGesture(event) {
    const points = touchPoints(event.touches);
    if (points.length >= 2) {
        graphPinch = pinchFromPoints(points[0], points[1]);
        touchPan = null;
        graphCanvas.classList.remove("is-panning");
        return;
    }
    if (points.length === 1) {
        startTouchPan(points[0]);
        return;
    }
    clearTouchGesture();
}

graphCanvas.addEventListener("touchend", finishTouchGesture);
graphCanvas.addEventListener("touchcancel", finishTouchGesture);

for (const eventName of ["gesturestart", "gesturechange", "gestureend"]) {
    graphCanvas.addEventListener(eventName, (event) => event.preventDefault());
}

window.addEventListener("resize", () => {
    if (graphAutoFit) {
        fitGraphToCanvas();
    }
});

function loadExampleGraph() {
    graphNodes.splice(0, graphNodes.length,
        { id: 0, x: 0, y: 0 },
        { id: 1, x: 2, y: 0 },
        { id: 2, x: 2, y: 2 },
        { id: 3, x: 4, y: 2 },
        { id: 4, x: 4, y: 4 }
    );
    graphEdges.splice(0, graphEdges.length,
        { from: 0, to: 1, cost: 2 },
        { from: 1, to: 0, cost: 2 },
        { from: 1, to: 2, cost: 3 },
        { from: 2, to: 1, cost: 3 },
        { from: 2, to: 3, cost: 2 },
        { from: 3, to: 2, cost: 2 },
        { from: 3, to: 4, cost: 4 },
        { from: 4, to: 3, cost: 4 },
        { from: 1, to: 4, cost: 6 },
        { from: 4, to: 1, cost: 6 }
    );
    showingExampleGraph = true;
    updateNodeSelectors();
    renderGraph();
    graphStatus.textContent = "Example graph loaded. Bot data will replace it when received.";
}

loadExampleButton.addEventListener("click", loadExampleGraph);
loadExampleGraph();

document.getElementById("node-form").addEventListener("submit", (event) => {
    event.preventDefault();

    const x = Number(document.getElementById("node-x").value);
    const y = Number(document.getElementById("node-y").value);

    if (!Number.isFinite(x) || !Number.isFinite(y)) {
        graphStatus.textContent = "Enter valid X and Y coordinates.";
        return;
    }

    const manualNodeCount = graphNodes.filter(node => typeof node.id === "string").length;
    const id = `web-${manualNodeCount}`;
    graphNodes.push({ id, x, y });
    updateNodeSelectors();
    renderGraph();
    graphStatus.textContent = `Added node ${id} at (${x}, ${y}).`;
});

addEdgeButton.addEventListener("click", () => {
    const from = parseNodeId(edgeFrom.value);
    const to = parseNodeId(edgeTo.value);

    if (from === to) {
        graphStatus.textContent = "Choose two different nodes for an edge.";
        return;
    }

    if (graphEdges.some(edge => edge.from === from && edge.to === to)) {
        graphStatus.textContent = `Edge ${from} → ${to} already exists.`;
        return;
    }

    const cost = Number(document.getElementById("edge-cost").value);
    if (!Number.isFinite(cost) || cost < 0) {
        graphStatus.textContent = "Enter a valid non-negative edge cost.";
        return;
    }

    graphEdges.push({ from, to, cost });
    renderGraph();
    graphStatus.textContent = `Added edge ${from} → ${to} with cost ${formatCost(cost)}.`;
});

function parseNodeId(value) {
    return /^\d+$/.test(value) ? Number(value) : value;
}

clearGraphButton.addEventListener("click", () => {
    graphNodes.length = 0;
    graphEdges.length = 0;
    showingExampleGraph = false;
    updateNodeSelectors();
    renderGraph();
    graphStatus.textContent = "Graph cleared. Add a node to start again.";
});

function updateNodeSelectors() {
    [edgeFrom, edgeTo].forEach(select => {
        select.replaceChildren();
        graphNodes.forEach(node => {
            const option = document.createElement("option");
            option.value = node.id;
            option.textContent = `Node ${node.id} (${node.x}, ${node.y})`;
            select.append(option);
        });
        select.disabled = graphNodes.length < 2;
    });

    addEdgeButton.disabled = graphNodes.length < 2;
    clearGraphButton.disabled = graphNodes.length === 0;
}

function renderGraph() {
    graphSvg.querySelectorAll(".graph-edge, .graph-node, .graph-label, .graph-coordinate, .graph-cost, .graph-grid, .graph-grid-label, .graph-empty")
        .forEach(element => element.remove());

    setMazeFrame();
    drawMazeGrid();

    if (graphNodes.length === 0) {
        return;
    }

    const positions = getGraphPositions();
    const routes = routeGraphEdges(positions);
    includeEdgeCurves(routes);

    routes.forEach(route => {
        const path = document.createElementNS(svgNamespace, "path");
        path.classList.add("graph-edge");
        path.setAttribute("d", route.d);
        path.setAttribute("marker-end", "url(#edge-arrow)");
        if (graphEdges.some(candidate => candidate.from === route.edge.to && candidate.to === route.edge.from)) {
            path.setAttribute("marker-start", "url(#edge-arrow)");
        }
        graphSvg.append(path);

        const midpoint = path.getPointAtLength(path.getTotalLength() / 2);
        const costLabel = document.createElementNS(svgNamespace, "text");
        costLabel.classList.add("graph-cost");
        costLabel.setAttribute("x", midpoint.x);
        costLabel.setAttribute("y", midpoint.y);
        costLabel.textContent = formatEdgeCost(route.edge);
        graphSvg.append(costLabel);
    });

    graphNodes.forEach(node => {
        const position = positions.get(node.id);
        const circle = document.createElementNS(svgNamespace, "circle");
        circle.classList.add("graph-node");
        circle.setAttribute("cx", position.x);
        circle.setAttribute("cy", position.y);
        circle.setAttribute("r", nodeRadius);
        graphSvg.append(circle);

        const label = document.createElementNS(svgNamespace, "text");
        label.classList.add("graph-label");
        label.setAttribute("x", position.x);
        label.setAttribute("y", position.y - 3);
        label.textContent = String(node.id);
        graphSvg.append(label);

        const coordinateLabel = document.createElementNS(svgNamespace, "text");
        coordinateLabel.classList.add("graph-coordinate");
        coordinateLabel.setAttribute("x", position.x);
        coordinateLabel.setAttribute("y", position.y + 14);
        coordinateLabel.textContent = `(${node.x}, ${node.y})`;
        graphSvg.append(coordinateLabel);
    });

    if (graphAutoFit) {
        requestAnimationFrame(fitGraphToCanvas);
    }
}

function setMazeFrame() {
    const span = (mazeCells - 1) * graphCellSpacing;
    const size = span + graphPadding * 2;
    graphLayout = {
        originX: graphPadding,
        originY: graphPadding + span,
        size
    };
    graphSvg.setAttribute("viewBox", `0 0 ${size} ${size}`);
    graphSvg.setAttribute("width", size);
    graphSvg.setAttribute("height", size);
}

function cellPosition(x, y) {
    return {
        x: graphLayout.originX + x * graphCellSpacing,
        y: graphLayout.originY - y * graphCellSpacing
    };
}

function drawMazeGrid() {
    for (let index = 0; index < mazeCells; index++) {
        const verticalStart = cellPosition(index, 0);
        const verticalEnd = cellPosition(index, mazeCells - 1);
        const vertical = document.createElementNS(svgNamespace, "line");
        vertical.classList.add("graph-grid");
        vertical.setAttribute("x1", verticalStart.x);
        vertical.setAttribute("y1", verticalStart.y);
        vertical.setAttribute("x2", verticalEnd.x);
        vertical.setAttribute("y2", verticalEnd.y);
        graphSvg.append(vertical);

        const horizontalStart = cellPosition(0, index);
        const horizontalEnd = cellPosition(mazeCells - 1, index);
        const horizontal = document.createElementNS(svgNamespace, "line");
        horizontal.classList.add("graph-grid");
        horizontal.setAttribute("x1", horizontalStart.x);
        horizontal.setAttribute("y1", horizontalStart.y);
        horizontal.setAttribute("x2", horizontalEnd.x);
        horizontal.setAttribute("y2", horizontalEnd.y);
        graphSvg.append(horizontal);

        const xLabel = document.createElementNS(svgNamespace, "text");
        xLabel.classList.add("graph-grid-label");
        xLabel.setAttribute("x", verticalStart.x);
        xLabel.setAttribute("y", verticalStart.y + 28);
        xLabel.textContent = String(index);
        graphSvg.append(xLabel);

        const yLabel = document.createElementNS(svgNamespace, "text");
        yLabel.classList.add("graph-grid-label");
        yLabel.setAttribute("x", horizontalStart.x - 14);
        yLabel.setAttribute("y", horizontalStart.y + 5);
        yLabel.setAttribute("text-anchor", "end");
        yLabel.textContent = String(index);
        graphSvg.append(yLabel);
    }
}

function getGraphPositions() {
    return new Map(graphNodes.map(node => [node.id, cellPosition(node.x, node.y)]));
}

function setGraphView(nextZoom, contentX, contentY, screenX, screenY) {
    const minimumZoom = getFitZoom();
    const maximumZoom = Math.max(4, minimumZoom);
    const zoom = Math.min(maximumZoom, Math.max(minimumZoom, nextZoom));
    if (!Number.isFinite(zoom) || zoom <= 0) {
        return;
    }

    graphAutoFit = false;
    graphZoom = zoom;
    graphOffsetX = screenX - contentX * graphZoom;
    graphOffsetY = screenY - contentY * graphZoom;
    applyGraphZoom();
}

function zoomGraphAt(factor, pointerX, pointerY) {
    const contentX = (pointerX - graphOffsetX) / graphZoom;
    const contentY = (pointerY - graphOffsetY) / graphZoom;
    setGraphView(graphZoom * factor, contentX, contentY, pointerX, pointerY);
}

function applyGraphZoom() {
    graphSvg.style.transformOrigin = "0 0";
    graphSvg.style.transform = `translate(${graphOffsetX}px, ${graphOffsetY}px) scale(${graphZoom})`;
    graphZoomLevel.textContent = `${Math.round(graphZoom * 100)}%`;
}

function getFitZoom() {
    const viewBox = graphSvg.viewBox.baseVal;
    if (!viewBox.width || !viewBox.height || !graphCanvas.clientWidth || !graphCanvas.clientHeight) {
        return graphZoom;
    }

    return Math.min(graphCanvas.clientWidth / viewBox.width, graphCanvas.clientHeight / viewBox.height);
}

function fitGraphToCanvas() {
    if (!graphSvg.viewBox.baseVal.width || !graphCanvas.clientWidth || !graphCanvas.clientHeight) {
        return;
    }

    const viewBox = graphSvg.viewBox.baseVal;
    graphZoom = getFitZoom();
    graphOffsetX = (graphCanvas.clientWidth - viewBox.width * graphZoom) / 2;
    graphOffsetY = (graphCanvas.clientHeight - viewBox.height * graphZoom) / 2;
    applyGraphZoom();
}

function routeGraphEdges(positions) {
    const placed = [];
    const edges = getUniqueGraphEdges().slice().sort((first, second) =>
        edgeSpan(first, positions) - edgeSpan(second, positions));

    return edges.map(edge => {
        const route = chooseEdgeRoute(edge, positions, placed);
        placed.push(route);
        return route;
    });
}

function chooseEdgeRoute(edge, positions, placed) {
    const from = positions.get(edge.from);
    const to = positions.get(edge.to);
    const midpoint = { x: (from.x + to.x) / 2, y: (from.y + to.y) / 2 };
    const deltaX = to.x - from.x;
    const deltaY = to.y - from.y;
    const length = Math.hypot(deltaX, deltaY) || 1;
    const perpendicular = { x: -deltaY / length, y: deltaX / length };
    const straight = straightRoute(edge, from, to, midpoint);
    if (routeIsOpen(straight, positions, from, to, placed)) {
        return straight;
    }

    const maxOffset = Math.min(length * 0.9, graphCellSpacing * 1.6);
    let closest = straight;
    let closestSeparation = separationFromPlaced(straight, placed);

    for (let offset = edgeGap / 2; offset <= maxOffset; offset += edgeGap / 2) {
        for (const sign of [1, -1]) {
            const route = curveRoute(edge, from, to, midpoint, perpendicular, sign * offset, positions);
            if (!route) {
                continue;
            }
            const separation = separationFromPlaced(route, placed);
            if (separation >= edgeGap) {
                return route;
            }
            if (separation > closestSeparation) {
                closest = route;
                closestSeparation = separation;
            }
        }
    }

    return closest;
}

function straightRoute(edge, from, to, midpoint) {
    const straightStart = getCircleExitPoint(from, midpoint, edgeClearance);
    const straightEnd = getCircleExitPoint(to, midpoint, edgeClearance);
    const samples = [];
    for (let step = 0; step <= 24; step++) {
        const progress = step / 24;
        samples.push({
            x: straightStart.x + (straightEnd.x - straightStart.x) * progress,
            y: straightStart.y + (straightEnd.y - straightStart.y) * progress
        });
    }
    return {
        edge,
        d: `M ${straightStart.x} ${straightStart.y} L ${straightEnd.x} ${straightEnd.y}`,
        samples,
        ends: [from, to]
    };
}

function routeIsOpen(route, positions, from, to, placed) {
    return !routeHitsNode(route, positions, from, to) && separationFromPlaced(route, placed) >= edgeGap;
}

function routeHitsNode(route, positions, from, to) {
    for (const center of positions.values()) {
        if (center === from || center === to) {
            continue;
        }
        if (route.samples.some(point => Math.hypot(point.x - center.x, point.y - center.y) < edgeClearance)) {
            return true;
        }
    }
    return false;
}

function curveRoute(edge, from, to, midpoint, perpendicular, offset, positions) {
    const control = {
        x: midpoint.x + perpendicular.x * offset,
        y: midpoint.y + perpendicular.y * offset
    };
    const curveStart = getCircleExitPoint(from, control, edgeClearance);
    const curveEnd = getCircleExitPoint(to, control, edgeClearance);
    if (!isEdgePathClear(curveStart, control, curveEnd, positions, from, to)) {
        return null;
    }

    return {
        edge,
        d: `M ${curveStart.x} ${curveStart.y} Q ${control.x} ${control.y} ${curveEnd.x} ${curveEnd.y}`,
        samples: sampleQuadratic(curveStart, control, curveEnd),
        ends: [from, to]
    };
}

function edgeSpan(edge, positions) {
    const from = positions.get(edge.from);
    const to = positions.get(edge.to);
    return Math.hypot(to.x - from.x, to.y - from.y);
}

function sampleQuadratic(start, control, end) {
    const samples = [];
    for (let step = 0; step <= 48; step++) {
        const progress = step / 48;
        const inverse = 1 - progress;
        samples.push({
            x: inverse ** 2 * start.x + 2 * inverse * progress * control.x + progress ** 2 * end.x,
            y: inverse ** 2 * start.y + 2 * inverse * progress * control.y + progress ** 2 * end.y
        });
    }
    return samples;
}

function separationFromPlaced(route, placed) {
    const samples = route.samples.filter(point => farFromEnds(point, route.ends));
    if (samples.length === 0 || placed.length === 0) {
        return Infinity;
    }

    let nearest = Infinity;
    placed.forEach(other => {
        const otherSamples = other.samples.filter(point => farFromEnds(point, other.ends));
        samples.forEach(point => {
            otherSamples.forEach(otherPoint => {
                nearest = Math.min(nearest, Math.hypot(point.x - otherPoint.x, point.y - otherPoint.y));
            });
        });
    });
    return nearest;
}

function farFromEnds(point, ends) {
    return ends.every(end => Math.hypot(point.x - end.x, point.y - end.y) > edgeClearance + edgeGap);
}

function includeEdgeCurves(routes) {
    const box = graphSvg.viewBox.baseVal;
    let minX = box.x;
    let minY = box.y;
    let maxX = box.x + box.width;
    let maxY = box.y + box.height;
    const margin = 32;

    routes.forEach(route => {
        route.samples.forEach(point => {
            minX = Math.min(minX, point.x - margin);
            minY = Math.min(minY, point.y - margin);
            maxX = Math.max(maxX, point.x + margin);
            maxY = Math.max(maxY, point.y + margin);
        });
    });

    const width = maxX - minX;
    const height = maxY - minY;
    graphSvg.setAttribute("viewBox", `${minX} ${minY} ${width} ${height}`);
    graphSvg.setAttribute("width", width);
    graphSvg.setAttribute("height", height);
}

function getCircleExitPoint(center, toward, clearance) {
    const deltaX = toward.x - center.x;
    const deltaY = toward.y - center.y;
    const length = Math.hypot(deltaX, deltaY) || 1;

    return {
        x: center.x + deltaX / length * clearance,
        y: center.y + deltaY / length * clearance
    };
}

function isEdgePathClear(start, control, end, positions, from, to) {
    const samples = sampleQuadratic(start, control, end);

    return samples.every(point => {
        for (const center of positions.values()) {
            if (center === from || center === to) {
                continue;
            }
            if (Math.hypot(point.x - center.x, point.y - center.y) < edgeClearance) {
                return false;
            }
        }
        return true;
    });
}

function getUniqueGraphEdges() {
    const seen = new Set();

    return graphEdges.filter(edge => {
        const endpoints = [String(edge.from), String(edge.to)].sort();
        const key = `${endpoints[0]}:${endpoints[1]}`;
        if (seen.has(key)) {
            return false;
        }
        seen.add(key);
        return true;
    });
}

function formatCost(cost) {
    if (cost === null || cost === undefined || !Number.isFinite(Number(cost))) {
        return "?";
    }

    return String(Number(Number(cost).toFixed(2)));
}

function formatEdgeCost(edge) {
    const reverseEdge = graphEdges.find(candidate => candidate.from === edge.to && candidate.to === edge.from);
    if (reverseEdge && Number(reverseEdge.cost) !== Number(edge.cost)) {
        return `${formatCost(edge.cost)} / ${formatCost(reverseEdge.cost)}`;
    }

    return formatCost(edge.cost);
}


/**
 * Sends one PID gain from an Apply button to the robot.
 * @param {string} parameter - Gain name, such as "Kp_dist".
 * @param {string} inputId - Id of the input that holds the typed value.
 * @returns {Promise<void>}
 */
async function setPID(parameter, inputId) {

    const input = document.getElementById(inputId); 
    const value = Number(input.value);
    const status = document.getElementById("pid-status");

    if (input.value === "" || !Number.isFinite(value)) {
        status.textContent = "Enter a valid number.";
        return;
    }

    if (!dashboardConnected) {
        status.textContent = "Not connected to the dashboard server.";
        return;
    }

    try {
        const response = await fetch("/command", {
            method: "POST",
            headers: { "Content-Type": "application/x-www-form-urlencoded" },
            body: `line=${encodeURIComponent(`SET,${parameter},${value}`)}`,
        });
        const responseText = (await response.text()).trim();
        if (!response.ok) throw new Error(responseText || "rejected");
        status.textContent = responseText || `Set ${parameter} = ${value}`;
    } catch (err) {
        status.textContent = err && err.message ? err.message : "Could not send";
    }
}
