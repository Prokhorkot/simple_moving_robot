"use strict";

const points = [
    [2, 4], [3, 12], [4, 8], [5, 14], [8, 6], [6, 2], [7, 10.5],
    [9, 15], [10, 4.5], [11, 10], [12, 1], [13, 13],
    [15, 7], [16, 3], [18, 11]
];
const domain = { lower: [0, 0], upper: [20, 16] };

function build(indices, axis = 0, region = domain) {
    if (indices.length === 0) {
        return null;
    }

    // Sorting this small demo subset selects the same median as nth_element.
    // The sample points have distinct coordinates on each axis.
    const ordered = indices.slice().sort((a, b) => points[a][axis] - points[b][axis]);
    const median = Math.floor(ordered.length / 2);
    const pointIndex = ordered[median];
    const point = points[pointIndex];
    const leftRegion = { lower: region.lower.slice(), upper: region.upper.slice() };
    const rightRegion = { lower: region.lower.slice(), upper: region.upper.slice() };
    leftRegion.upper[axis] = point[axis];
    rightRegion.lower[axis] = point[axis];

    const left = build(ordered.slice(0, median), 1 - axis, leftRegion);
    const right = build(ordered.slice(median + 1), 1 - axis, rightRegion);
    const lower = point.slice();
    const upper = point.slice();
    for (const child of [left, right]) {
        if (child) {
            for (let coordinate = 0; coordinate < 2; coordinate++) {
                lower[coordinate] = Math.min(lower[coordinate], child.lower[coordinate]);
                upper[coordinate] = Math.max(upper[coordinate], child.upper[coordinate]);
            }
        }
    }
    return { pointIndex, axis, region, lower, upper, left, right, size: ordered.length };
}

function distance(first, second) {
    return Math.hypot(first[0] - second[0], first[1] - second[1]);
}

function traceSearch(root, queryIndex, radius) {
    const query = points[queryIndex];
    const steps = [];

    function collect(node) {
        if (!node) {
            return;
        }
        const closest = query.map((coordinate, axis) =>
            Math.max(node.lower[axis], Math.min(coordinate, node.upper[axis]))
        );
        const boxDistance = distance(query, closest);
        if (boxDistance > radius) {
            steps.push({ node, closest, boxDistance, kind: "prune" });
            return;
        }
        const pointDistance = distance(query, points[node.pointIndex]);
        const kind = pointDistance <= radius ? "hit" : "miss";
        steps.push({ node, closest, boxDistance, pointDistance, kind });
        collect(node.left);
        collect(node.right);
    }

    collect(root);
    return steps;
}

const tree = build(points.map((_, index) => index));
const querySelect = document.getElementById("query");
const radiusInput = document.getElementById("radius");
const splitToggle = document.getElementById("splits");
const canvas = document.getElementById("space");
const ctx = canvas.getContext("2d");
const back = document.getElementById("back");
const next = document.getElementById("next");
const play = document.getElementById("play");
const theme = getComputedStyle(document.documentElement);
const colors = Object.fromEntries(
    ["plot", "border", "text", "muted", "query", "active", "hit", "pruned", "x-split", "y-split"]
        .map(name => [name, theme.getPropertyValue("--" + name).trim()])
);

for (const [index, [x, y]] of points.entries()) {
    const option = document.createElement("option");
    option.value = index;
    option.textContent = "#" + index + " (" + x + ", " + y + ")";
    querySelect.append(option);
}
querySelect.value = "4";

let steps = [];
let stepIndex = 0;
let timer = null;

function drawSpace(processed, current) {
    const { width, height } = canvas.getBoundingClientRect();
    if (width < 2 || height < 2) {
        return;
    }
    const pixelRatio = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * pixelRatio);
    canvas.height = Math.round(height * pixelRatio);
    ctx.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);

    const scale = Math.min((width - 51) / domain.upper[0], (height - 43) / domain.upper[1]);
    const plotWidth = domain.upper[0] * scale;
    const plotHeight = domain.upper[1] * scale;
    const left = (width - plotWidth) / 2 + 5;
    const top = (height - plotHeight) / 2 - 3;
    const toX = x => left + x * scale;
    const toY = y => top + plotHeight - y * scale;
    const query = points[Number(querySelect.value)];
    const radius = radiusInput.valueAsNumber;
    const hits = new Set(processed.filter(step => step.kind === "hit").map(step => step.node.pointIndex));

    function line(x1, y1, x2, y2, color, dash = []) {
        ctx.beginPath();
        ctx.strokeStyle = color;
        ctx.setLineDash(dash);
        ctx.moveTo(toX(x1), toY(y1));
        ctx.lineTo(toX(x2), toY(y2));
        ctx.stroke();
        ctx.setLineDash([]);
    }

    function drawSplit(node) {
        if (!node || (!node.left && !node.right)) {
            return;
        }
        const [x, y] = points[node.pointIndex];
        const { lower, upper } = node.region;
        if (node.axis === 0) {
            line(x, lower[1], x, upper[1], colors["x-split"], [4, 4]);
        } else {
            line(lower[0], y, upper[0], y, colors["y-split"], [4, 4]);
        }
        drawSplit(node.left);
        drawSplit(node.right);
    }

    function drawBounds(node, color, dashed, opacity) {
        const x = toX(node.lower[0]);
        const y = toY(node.upper[1]);
        const boxWidth = Math.max(2, (node.upper[0] - node.lower[0]) * scale);
        const boxHeight = Math.max(2, (node.upper[1] - node.lower[1]) * scale);
        ctx.save();
        ctx.globalAlpha = opacity;
        ctx.fillStyle = color;
        ctx.fillRect(x, y, boxWidth, boxHeight);
        ctx.restore();
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        ctx.setLineDash(dashed ? [5, 4] : []);
        ctx.strokeRect(x, y, boxWidth, boxHeight);
        ctx.setLineDash([]);
    }

    ctx.font = "12px system-ui";
    ctx.fillStyle = colors.muted;
    ctx.textAlign = "center";
    for (let x = 0; x <= domain.upper[0]; x += 2) {
        ctx.fillText(x, toX(x), toY(0) + 17);
    }
    ctx.textAlign = "right";
    for (let y = 0; y <= domain.upper[1]; y += 2) {
        ctx.fillText(y, toX(0) - 7, toY(y) + 4);
    }
    ctx.fillText("x", toX(domain.upper[0]) + 13, toY(0) + 17);
    ctx.fillText("y", toX(0) - 7, toY(domain.upper[1]) - 8);

    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, plotWidth, plotHeight);
    ctx.clip();
    ctx.lineWidth = 1;
    for (let x = 0; x <= domain.upper[0]; x += 2) {
        line(x, 0, x, domain.upper[1], colors.border);
    }
    for (let y = 0; y <= domain.upper[1]; y += 2) {
        line(0, y, domain.upper[0], y, colors.border);
    }
    if (splitToggle.checked) {
        ctx.globalAlpha = 0.62;
        drawSplit(tree);
        ctx.globalAlpha = 1;
    }
    for (const step of processed) {
        if (step.kind === "prune" && step !== current) {
            drawBounds(step.node, colors.pruned, true, 0.09);
        }
    }
    if (current) {
        const pruned = current.kind === "prune";
        drawBounds(current.node, pruned ? colors.pruned : colors.active, pruned, 0.16);
    }

    ctx.beginPath();
    ctx.arc(toX(query[0]), toY(query[1]), radius * scale, 0, 2 * Math.PI);
    ctx.save();
    ctx.globalAlpha = 0.11;
    ctx.fillStyle = colors.query;
    ctx.fill();
    ctx.restore();
    ctx.strokeStyle = colors.query;
    ctx.lineWidth = 2;
    ctx.stroke();

    if (current && current.boxDistance > 0) {
        const color = current.kind === "prune" ? colors.pruned : colors.active;
        line(...query, ...current.closest, color, [4, 4]);
        ctx.fillStyle = color;
        ctx.fillRect(toX(current.closest[0]) - 3, toY(current.closest[1]) - 3, 6, 6);
    }

    ctx.textAlign = "left";
    for (const [index, [x, y]] of points.entries()) {
        const selected = index === Number(querySelect.value);
        const active = current?.node.pointIndex === index && current.kind !== "prune";
        ctx.beginPath();
        ctx.fillStyle = selected ? colors.query : hits.has(index) ? colors.hit : colors.muted;
        ctx.arc(toX(x), toY(y), selected || active ? 5 : 3.8, 0, 2 * Math.PI);
        ctx.fill();
        if (active) {
            ctx.strokeStyle = colors.active;
            ctx.stroke();
        }
        ctx.fillStyle = colors.text;
        ctx.fillText("#" + index, toX(x) + 6, Math.max(top + 13, toY(y) - 6));
    }
    ctx.restore();
    ctx.lineWidth = 1;
    ctx.strokeStyle = colors.border;
    ctx.strokeRect(left, top, plotWidth, plotHeight);
}

function render() {
    const radius = radiusInput.valueAsNumber;
    const processed = steps.slice(0, stepIndex);
    const finished = stepIndex > steps.length;
    const current = finished ? null : processed.at(-1);
    const accepted = processed.filter(step => step.kind === "hit").map(step => step.node.pointIndex);
    const skipped = processed.filter(step => step.kind === "prune").reduce((sum, step) => sum + step.node.size, 0);
    const setText = (id, value) => { document.getElementById(id).textContent = value; };

    setText("radius-value", radius.toFixed(1));
    setText("step-count", "Step " + stepIndex + " of " + (steps.length + 1));
    setText("boxes", processed.length);
    setText("tested", processed.length - processed.filter(step => step.kind === "prune").length);
    setText("skipped", skipped);

    if (finished) {
        accepted.sort((a, b) => a - b);
        setText("decision", "Return sorted indices");
        setText("detail", "Traversal is complete. The caller receives the matching indices in input order.");
    } else if (current) {
        const { node, boxDistance, pointDistance, kind } = current;
        const boxCheck = "Box distance " + boxDistance.toFixed(2) + (kind === "prune" ? " > " : " ≤ ") + radius + ". ";
        if (kind === "prune") {
            setText("decision", "Prune subtree #" + node.pointIndex);
            setText("detail", boxCheck + "Skip all " + node.size + " points in this subtree.");
        } else {
            setText("decision", (kind === "hit" ? "Accept point #" : "Reject point #") + node.pointIndex);
            setText("detail", boxCheck + "Point distance " + pointDistance.toFixed(2)
                + (kind === "hit" ? " ≤ " : " > ") + radius + ".");
        }
    } else {
        setText("decision", "Start at the root");
        setText("detail", "Check the root subtree’s box first. Next visits the root and follows the left child before the right.");
    }

    setText("result-label", finished ? "Returned indices" : "Accepted so far in traversal order");
    setText("result", "[" + accepted.join(", ") + "]");
    back.disabled = stepIndex === 0;
    next.disabled = finished;
    play.textContent = timer !== null ? "Pause" : finished ? "Replay" : "Play";
    drawSpace(processed, current);
}

function stopPlayback() {
    if (timer !== null) {
        clearInterval(timer);
        timer = null;
    }
}

function startQuery() {
    stopPlayback();
    steps = traceSearch(tree, Number(querySelect.value), radiusInput.valueAsNumber);
    stepIndex = 0;
    render();
}

back.addEventListener("click", () => {
    stopPlayback();
    stepIndex = Math.max(0, stepIndex - 1);
    render();
});
next.addEventListener("click", () => {
    stopPlayback();
    stepIndex = Math.min(steps.length + 1, stepIndex + 1);
    render();
});
play.addEventListener("click", () => {
    if (timer !== null) {
        stopPlayback();
    } else {
        if (stepIndex > steps.length) {
            stepIndex = 0;
        }
        timer = setInterval(() => {
            stepIndex++;
            if (stepIndex > steps.length) {
                stopPlayback();
            }
            render();
        }, 720);
    }
    render();
});
querySelect.addEventListener("change", startQuery);
radiusInput.addEventListener("input", startQuery);
splitToggle.addEventListener("change", render);
new ResizeObserver(render).observe(canvas);
startQuery();
