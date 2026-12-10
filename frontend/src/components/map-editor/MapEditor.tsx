'use client';
import React, { useRef, useEffect, useLayoutEffect, useState, useCallback } from 'react';
import { Brush, Square, Circle, Minus, Eye, EyeOff, Eraser, ZoomIn, ZoomOut, RotateCcw, Save, Layers, Hexagon, Undo, Redo, RefreshCw, Loader2, WifiOff, History, Sparkles } from 'lucide-react';
import { MapMetadata } from '@/utils/ros/mapFileUtils';
import { occupancyGridToImageData, canvasToOccupancyGrid, gridInfoToMapMetadata } from '@/utils/ros/occupancyGridConversion';
import { useRosMapEditor } from '@/hooks/ros/useRosMapEditor';
import { useAiMapClean } from '@/hooks/useAiMapClean';
import { MAX_CLEAN_PASSES } from '@/lib/agent/mapCleanPrompts';
import { setupWebGL } from '@/utils/webgl/mapShaders';
import { cn } from '@/utils/cn';
export type DrawingTool = 'brush' | 'eraser' | 'line' | 'rectangle' | 'circle' | 'polygon';
export type MapRegion = 'occupied' | 'free' | 'unknown';
interface MapEditorProps {
    className?: string;
}
const MIN_ZOOM = 0.1;
const MAX_ZOOM = 16;
// Stroke the current path twice (white halo + black core) so the cursor is
// visible on black, white, and the ~108-gray unknown region. px = 1 / zoom
// keeps the stroke a constant screen size since the overlay canvas is CSS-scaled.
function strokeTwoTone(ctx: CanvasRenderingContext2D, px: number) {
    ctx.globalAlpha = 0.9;
    ctx.strokeStyle = '#FFFFFF';
    ctx.lineWidth = 3 * px;
    ctx.stroke();
    ctx.strokeStyle = '#000000';
    ctx.lineWidth = px;
    ctx.stroke();
}
export function MapEditor({ className }: MapEditorProps) {
    const canvasRef = useRef<HTMLCanvasElement>(null);
    const previewCanvasRef = useRef<HTMLCanvasElement>(null);
    const toolPreviewCanvasRef = useRef<HTMLCanvasElement>(null);
    const [isDrawing, setIsDrawing] = useState(false);
    const [currentTool, setCurrentTool] = useState<DrawingTool>('brush');
    const [currentRegion, setCurrentRegion] = useState<MapRegion>('occupied');
    const [brushSize, setBrushSize] = useState(5);
    const [showThreshold, setShowThreshold] = useState(false);
    const [showInflation, setShowInflation] = useState(false);
    const [zoom, setZoom] = useState(1);
    const [mapSize, setMapSize] = useState({ w: 800, h: 600 });
    const containerRef = useRef<HTMLDivElement>(null);
    const pendingAnchorRef = useRef<{
        mapX: number;
        mapY: number;
        clientX: number;
        clientY: number;
    } | null>(null);
    const panDragRef = useRef<{
        startX: number;
        startY: number;
        scrollLeft: number;
        scrollTop: number;
    } | null>(null);
    const [mousePos, setMousePos] = useState<{
        x: number;
        y: number;
    } | null>(null);
    const [polygonPoints, setPolygonPoints] = useState<{
        x: number;
        y: number;
    }[]>([]);
    const [mapMetadata, setMapMetadata] = useState<MapMetadata>({
        image: 'map.pgm',
        resolution: 0.05,
        origin: [-10.0, -10.0, 0.0],
        negate: 0,
        occupied_thresh: 0.65,
        free_thresh: 0.196
    });
    const [robotRadius, setRobotRadius] = useState(0.3); // meters
    const [startPoint, setStartPoint] = useState<{
        x: number;
        y: number;
    } | null>(null);
    const [webglContext, setWebglContext] = useState<ReturnType<typeof setupWebGL> | null>(null);
    const [canvasVersion, setCanvasVersion] = useState(0); // Track canvas changes
    // Undo/Redo history management
    const [history, setHistory] = useState<ImageData[]>([]);
    const [historyIndex, setHistoryIndex] = useState(-1);
    // Robot map load/save
    const { isConnected, status: rosStatus, loadMapFromRobot, getCurrentMapPath, saveMapToRobot, restoreBackupOnRobot } = useRosMapEditor();
    const [mapLoaded, setMapLoaded] = useState(false);
    const [showSaveConfirm, setShowSaveConfirm] = useState(false);
    const [robotMapPath, setRobotMapPath] = useState<string | null>(null);
    const mapFrameIdRef = useRef('map');
    const rosBusy = rosStatus !== 'idle' && rosStatus !== 'error';
    // AI auto-clean
    const aiClean = useAiMapClean();
    const aiBusy = aiClean.state.phase === 'rendering' ||
        aiClean.state.phase === 'thinking' ||
        aiClean.state.phase === 'applying';
    // Get color for region based on thresholds
    const getRegionColor = useCallback((region: MapRegion): string => {
        const occupiedThresh = mapMetadata.occupied_thresh;
        const freeThresh = mapMetadata.free_thresh;
        const unknownValue = Math.round(((occupiedThresh + freeThresh) / 2) * 255);
        switch (region) {
            case 'occupied': return '#000000';
            case 'free': return '#FFFFFF';
            case 'unknown': return `rgb(${unknownValue},${unknownValue},${unknownValue})`;
        }
    }, [mapMetadata]);
    // Save current canvas state to history AFTER drawing is complete
    const saveToHistory = useCallback(() => {
        const canvas = canvasRef.current;
        if (!canvas)
            return;
        const ctx = canvas.getContext('2d', { willReadFrequently: true });
        if (!ctx)
            return;
        const imageData = ctx.getImageData(0, 0, canvas.width, canvas.height);
        // Remove any states after current index if we're not at the end
        const newHistory = history.slice(0, historyIndex + 1);
        // Add new state
        newHistory.push(imageData);
        // Keep only last 5 states as per requirement
        if (newHistory.length > 5) {
            newHistory.shift();
        }
        setHistory(newHistory);
        setHistoryIndex(newHistory.length - 1);
    }, [history, historyIndex]);
    // Perform undo operation
    const performUndo = useCallback(() => {
        if (historyIndex <= 0)
            return; // No more states to undo to
        const canvas = canvasRef.current;
        if (!canvas)
            return;
        const ctx = canvas.getContext('2d', { willReadFrequently: true });
        if (!ctx)
            return;
        const newIndex = historyIndex - 1;
        const imageData = history[newIndex];
        // Restore the previous state
        ctx.putImageData(imageData, 0, 0);
        setHistoryIndex(newIndex);
        // Trigger WebGL update
        setCanvasVersion(v => v + 1);
    }, [history, historyIndex]);
    // Perform redo operation
    const performRedo = useCallback(() => {
        if (historyIndex >= history.length - 1)
            return; // No more states to redo to
        const canvas = canvasRef.current;
        if (!canvas)
            return;
        const ctx = canvas.getContext('2d', { willReadFrequently: true });
        if (!ctx)
            return;
        const newIndex = historyIndex + 1;
        const imageData = history[newIndex];
        // Restore the next state
        ctx.putImageData(imageData, 0, 0);
        setHistoryIndex(newIndex);
        // Trigger WebGL update
        setCanvasVersion(v => v + 1);
    }, [history, historyIndex]);
    // Draw tool preview
    const drawToolPreview = useCallback(() => {
        const canvas = toolPreviewCanvasRef.current;
        if (!canvas)
            return;
        const ctx = canvas.getContext('2d', { willReadFrequently: true });
        if (!ctx)
            return;
        // Clear previous preview (also removes the ghost cursor after mouseleave)
        ctx.clearRect(0, 0, canvas.width, canvas.height);
        // One on-screen pixel expressed in map pixels — the overlay canvas is
        // CSS-scaled with the map, so screen-constant sizes must divide by zoom.
        const px = 1 / zoom;
        // Get the color for the current region
        const region = currentTool === 'eraser' ? 'free' : currentRegion;
        const color = getRegionColor(region);
        const drawPolygonDots = () => {
            ctx.globalAlpha = 0.9;
            for (const point of polygonPoints) {
                ctx.fillStyle = '#FFFFFF';
                ctx.beginPath();
                ctx.arc(point.x, point.y, 4 * px, 0, Math.PI * 2);
                ctx.fill();
                ctx.fillStyle = '#000000';
                ctx.beginPath();
                ctx.arc(point.x, point.y, 2.5 * px, 0, Math.PI * 2);
                ctx.fill();
            }
        };
        // With the mouse off-canvas, keep an in-progress polygon visible
        if (!mousePos) {
            if (currentTool === 'polygon' && polygonPoints.length > 0) {
                ctx.beginPath();
                ctx.moveTo(polygonPoints[0].x, polygonPoints[0].y);
                for (let i = 1; i < polygonPoints.length; i++) {
                    ctx.lineTo(polygonPoints[i].x, polygonPoints[i].y);
                }
                strokeTwoTone(ctx, px);
                drawPolygonDots();
                ctx.globalAlpha = 1;
            }
            return;
        }
        // Set styles with semi-transparency for preview
        ctx.globalAlpha = 0.5;
        ctx.fillStyle = color;
        ctx.strokeStyle = color;
        ctx.lineWidth = brushSize;
        ctx.lineCap = 'round';
        switch (currentTool) {
            case 'brush':
            case 'eraser':
                // Draw circle cursor
                ctx.beginPath();
                ctx.arc(mousePos.x, mousePos.y, brushSize / 2, 0, Math.PI * 2);
                ctx.fill();
                // Draw outline for better visibility
                strokeTwoTone(ctx, px);
                break;
            case 'line':
                if (isDrawing && startPoint) {
                    // Draw preview line, then a thin two-tone spine for visibility
                    ctx.beginPath();
                    ctx.moveTo(startPoint.x, startPoint.y);
                    ctx.lineTo(mousePos.x, mousePos.y);
                    ctx.stroke();
                    strokeTwoTone(ctx, px);
                }
                break;
            case 'rectangle':
                if (isDrawing && startPoint) {
                    // Draw preview rectangle with a two-tone outline
                    ctx.beginPath();
                    ctx.rect(Math.min(startPoint.x, mousePos.x), Math.min(startPoint.y, mousePos.y), Math.abs(mousePos.x - startPoint.x), Math.abs(mousePos.y - startPoint.y));
                    ctx.fill();
                    strokeTwoTone(ctx, px);
                }
                break;
            case 'circle':
                if (isDrawing && startPoint) {
                    // Draw preview circle
                    const radius = Math.sqrt(Math.pow(mousePos.x - startPoint.x, 2) +
                        Math.pow(mousePos.y - startPoint.y, 2));
                    ctx.beginPath();
                    ctx.arc(startPoint.x, startPoint.y, radius, 0, Math.PI * 2);
                    ctx.fill();
                    strokeTwoTone(ctx, px);
                }
                break;
            case 'polygon':
                // Draw existing polygon points and lines
                if (polygonPoints.length > 0) {
                    ctx.globalAlpha = 0.5;
                    ctx.beginPath();
                    ctx.moveTo(polygonPoints[0].x, polygonPoints[0].y);
                    // Draw lines between existing points
                    for (let i = 1; i < polygonPoints.length; i++) {
                        ctx.lineTo(polygonPoints[i].x, polygonPoints[i].y);
                    }
                    // Draw line to current mouse position
                    ctx.lineTo(mousePos.x, mousePos.y);
                    // Check if we're close to the first point (to close the polygon)
                    const closeDistance = 10 / zoom;
                    const firstPoint = polygonPoints[0];
                    const distance = Math.sqrt(Math.pow(mousePos.x - firstPoint.x, 2) +
                        Math.pow(mousePos.y - firstPoint.y, 2));
                    if (distance < closeDistance && polygonPoints.length > 2) {
                        // Show preview of closed polygon
                        ctx.closePath();
                        ctx.fill();
                        strokeTwoTone(ctx, px);
                        // Highlight the first point to indicate closing
                        ctx.fillStyle = '#4CAF50';
                        ctx.beginPath();
                        ctx.arc(firstPoint.x, firstPoint.y, 5 * px, 0, Math.PI * 2);
                        ctx.fill();
                    }
                    else {
                        // Stroke the path preview, then a thin two-tone spine
                        ctx.stroke();
                        strokeTwoTone(ctx, px);
                        drawPolygonDots();
                    }
                }
                break;
        }
        // Reset global alpha
        ctx.globalAlpha = 1;
    }, [currentTool, currentRegion, brushSize, mousePos, isDrawing, startPoint, getRegionColor, polygonPoints, zoom]);
    // Update tool preview when relevant states change
    useEffect(() => {
        drawToolPreview();
    }, [drawToolPreview]);
    // Clear polygon points when switching tools
    useEffect(() => {
        if (currentTool !== 'polygon') {
            setPolygonPoints([]);
        }
    }, [currentTool]);
    // Handle keyboard shortcuts
    useEffect(() => {
        const handleKeyDown = (e: KeyboardEvent) => {
            if (e.key === 'Escape' && currentTool === 'polygon') {
                setPolygonPoints([]);
            }
            // Handle Ctrl+Z for undo
            if ((e.ctrlKey || e.metaKey) && e.key === 'z' && !e.shiftKey) {
                e.preventDefault();
                performUndo();
            }
            // Handle Ctrl+Y or Ctrl+Shift+Z for redo
            if ((e.ctrlKey || e.metaKey) && (e.key === 'y' || (e.key === 'z' && e.shiftKey))) {
                e.preventDefault();
                performRedo();
            }
        };
        window.addEventListener('keydown', handleKeyDown);
        return () => window.removeEventListener('keydown', handleKeyDown);
    }, [currentTool, performUndo, performRedo]);
    // Initialize WebGL context
    useEffect(() => {
        if (!previewCanvasRef.current)
            return;
        const context = setupWebGL(previewCanvasRef.current);
        if (context) {
            console.log('WebGL context initialized successfully');
            setWebglContext(context);
        }
        else {
            console.error('Failed to initialize WebGL context');
        }
    }, []);
    // Fit the map inside the visible canvas area ("fill the page")
    const fitToContainer = useCallback((w: number, h: number) => {
        const el = containerRef.current;
        if (!el || !w || !h)
            return;
        const fit = Math.min(el.clientWidth / w, el.clientHeight / h);
        setZoom(Math.min(Math.max(fit, MIN_ZOOM), MAX_ZOOM));
    }, []);
    // Zoom keeping the map point under (clientX, clientY) fixed on screen.
    // The scroll correction happens in the layout effect below, once React
    // has applied the new CSS size.
    const zoomAtPoint = useCallback((factor: number, clientX: number, clientY: number) => {
        const canvas = canvasRef.current;
        if (!canvas)
            return;
        const rect = canvas.getBoundingClientRect();
        pendingAnchorRef.current = {
            mapX: (clientX - rect.left) / zoom,
            mapY: (clientY - rect.top) / zoom,
            clientX,
            clientY
        };
        setZoom(z => Math.min(Math.max(z * factor, MIN_ZOOM), MAX_ZOOM));
    }, [zoom]);
    useLayoutEffect(() => {
        const anchor = pendingAnchorRef.current;
        const container = containerRef.current;
        const canvas = canvasRef.current;
        if (!anchor || !container || !canvas)
            return;
        pendingAnchorRef.current = null;
        const containerRect = container.getBoundingClientRect();
        const wrapper = canvas.parentElement as HTMLElement;
        container.scrollLeft = wrapper.offsetLeft + anchor.mapX * zoom - (anchor.clientX - containerRect.left);
        container.scrollTop = wrapper.offsetTop + anchor.mapY * zoom - (anchor.clientY - containerRect.top);
    }, [zoom]);
    // Wheel zoom needs a native non-passive listener to preventDefault reliably
    useEffect(() => {
        const el = containerRef.current;
        if (!el)
            return;
        const onWheel = (e: WheelEvent) => {
            e.preventDefault();
            zoomAtPoint(e.deltaY > 0 ? 1 / 1.15 : 1.15, e.clientX, e.clientY);
        };
        el.addEventListener('wheel', onWheel, { passive: false });
        return () => el.removeEventListener('wheel', onWheel);
    }, [zoomAtPoint]);
    // Middle-mouse drag pans by scrolling the container
    const handlePanMouseDown = useCallback((e: React.MouseEvent<HTMLDivElement>) => {
        if (e.button !== 1)
            return;
        const el = containerRef.current;
        if (!el)
            return;
        e.preventDefault();
        panDragRef.current = {
            startX: e.clientX,
            startY: e.clientY,
            scrollLeft: el.scrollLeft,
            scrollTop: el.scrollTop
        };
        const onMove = (ev: MouseEvent) => {
            const drag = panDragRef.current;
            const container = containerRef.current;
            if (!drag || !container)
                return;
            container.scrollLeft = drag.scrollLeft - (ev.clientX - drag.startX);
            container.scrollTop = drag.scrollTop - (ev.clientY - drag.startY);
        };
        const onUp = () => {
            panDragRef.current = null;
            window.removeEventListener('mousemove', onMove);
            window.removeEventListener('mouseup', onUp);
        };
        window.addEventListener('mousemove', onMove);
        window.addEventListener('mouseup', onUp);
    }, []);
    // Load the connected robot's nav2 map into the canvas
    const handleLoadFromRobot = useCallback(async () => {
        try {
            const grid = await loadMapFromRobot();
            const canvas = canvasRef.current;
            if (!canvas)
                return;
            canvas.width = grid.info.width;
            canvas.height = grid.info.height;
            if (toolPreviewCanvasRef.current) {
                toolPreviewCanvasRef.current.width = grid.info.width;
                toolPreviewCanvasRef.current.height = grid.info.height;
            }
            setMapSize({ w: grid.info.width, h: grid.info.height });
            fitToContainer(grid.info.width, grid.info.height);
            const ctx = canvas.getContext('2d', { willReadFrequently: true })!;
            ctx.imageSmoothingEnabled = false;
            ctx.putImageData(occupancyGridToImageData(grid, mapMetadata), 0, 0);
            setMapMetadata(prev => gridInfoToMapMetadata(grid.info, prev));
            mapFrameIdRef.current = grid.header.frame_id || 'map';
            setCanvasVersion(v => v + 1);
            // Reset undo history to the freshly loaded map
            const loadedImageData = ctx.getImageData(0, 0, canvas.width, canvas.height);
            setHistory([loadedImageData]);
            setHistoryIndex(0);
            setMapLoaded(true);
            getCurrentMapPath().then(setRobotMapPath).catch(() => setRobotMapPath(null));
        }
        catch {
            // Errors are surfaced by the hook's notifications
        }
    }, [loadMapFromRobot, getCurrentMapPath, mapMetadata, fitToContainer]);
    // Auto-load the map when the robot connection is ready. Only fires from
    // 'idle' so a failed load doesn't retry in a loop — the reload button
    // remains available.
    useEffect(() => {
        if (isConnected && !mapLoaded && rosStatus === 'idle') {
            handleLoadFromRobot();
        }
    }, [isConnected, mapLoaded, rosStatus, handleLoadFromRobot]);
    const handleReloadFromRobot = useCallback(() => {
        const hasEdits = historyIndex > 0;
        if (hasEdits && !window.confirm('Reload the map from the robot? Your unsaved edits will be lost.')) {
            return;
        }
        handleLoadFromRobot();
    }, [historyIndex, handleLoadFromRobot]);
    const handleSaveToRobot = useCallback(async () => {
        setShowSaveConfirm(false);
        const canvas = canvasRef.current;
        if (!canvas)
            return;
        try {
            const grid = canvasToOccupancyGrid(canvas, mapMetadata, mapFrameIdRef.current);
            await saveMapToRobot(grid, robotMapPath);
        }
        catch {
            // Errors are surfaced by the hook's notifications
        }
    }, [mapMetadata, saveMapToRobot, robotMapPath]);
    const handleRestoreBackup = useCallback(async () => {
        if (!window.confirm('Restore the previous map from the backup? The current map on the robot will be replaced.')) {
            return;
        }
        try {
            await restoreBackupOnRobot();
            await handleLoadFromRobot();
        }
        catch {
            // Errors are surfaced by the hook's notifications
        }
    }, [restoreBackupOnRobot, handleLoadFromRobot]);
    const handleAiClean = useCallback(() => {
        const canvas = canvasRef.current;
        if (!canvas)
            return;
        void aiClean.run(canvas, mapMetadata, mapMetadata.resolution, (img) => {
            const ctx = canvas.getContext('2d', { willReadFrequently: true })!;
            ctx.putImageData(img, 0, 0);
            setCanvasVersion(v => v + 1);
            // Single undo step; Ctrl+Z restores the pre-clean map
            saveToHistory();
        });
    }, [aiClean, mapMetadata, saveToHistory]);
    // Add canvas-based inflation fallback
    const drawInflationCanvas = useCallback(() => {
        if (!canvasRef.current || !previewCanvasRef.current || !showInflation)
            return;
        const sourceCanvas = canvasRef.current;
        const previewCanvas = previewCanvasRef.current;
        // Ensure canvases match size
        if (previewCanvas.width !== sourceCanvas.width || previewCanvas.height !== sourceCanvas.height) {
            previewCanvas.width = sourceCanvas.width;
            previewCanvas.height = sourceCanvas.height;
        }
        const ctx = previewCanvas.getContext('2d', { willReadFrequently: true });
        if (!ctx)
            return;
        const sourceCtx = sourceCanvas.getContext('2d', { willReadFrequently: true });
        if (!sourceCtx)
            return;
        // Get source image data
        const sourceData = sourceCtx.getImageData(0, 0, sourceCanvas.width, sourceCanvas.height);
        const pixels = sourceData.data;
        // Create output image data
        const outputData = ctx.createImageData(sourceCanvas.width, sourceCanvas.height);
        const output = outputData.data;
        const inflationPixels = Math.ceil(robotRadius / mapMetadata.resolution);
        const width = sourceCanvas.width;
        const height = sourceCanvas.height;
        // Process each pixel
        for (let y = 0; y < height; y++) {
            for (let x = 0; x < width; x++) {
                const idx = (y * width + x) * 4;
                const gray = pixels[idx];
                // Check if this is a free space pixel
                if (gray > 230) { // Free space (white)
                    // Check if any occupied pixel is within inflation radius
                    let inflated = false;
                    for (let dy = -inflationPixels; dy <= inflationPixels && !inflated; dy++) {
                        for (let dx = -inflationPixels; dx <= inflationPixels && !inflated; dx++) {
                            const dist = Math.sqrt(dx * dx + dy * dy);
                            if (dist <= inflationPixels) {
                                const nx = x + dx;
                                const ny = y + dy;
                                if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
                                    const nidx = (ny * width + nx) * 4;
                                    if (pixels[nidx] < 25) { // Occupied (black)
                                        inflated = true;
                                    }
                                }
                            }
                        }
                    }
                    if (inflated) {
                        // Inflated area - red
                        output[idx] = 255;
                        output[idx + 1] = 0;
                        output[idx + 2] = 0;
                        output[idx + 3] = 180;
                    }
                    else {
                        // Non-inflated free space - transparent
                        output[idx] = 0;
                        output[idx + 1] = 0;
                        output[idx + 2] = 0;
                        output[idx + 3] = 0;
                    }
                }
                else if (gray < 25) {
                    // Occupied space - blue
                    output[idx] = 0;
                    output[idx + 1] = 0;
                    output[idx + 2] = 200;
                    output[idx + 3] = 180;
                }
                else {
                    // Unknown space - yellow
                    output[idx] = 255;
                    output[idx + 1] = 255;
                    output[idx + 2] = 0;
                    output[idx + 3] = 100;
                }
            }
        }
        // Clear and draw the result
        ctx.clearRect(0, 0, previewCanvas.width, previewCanvas.height);
        ctx.putImageData(outputData, 0, 0);
    }, [showInflation, robotRadius, mapMetadata.resolution]);
    // Update WebGL preview with fallback
    useEffect(() => {
        if (!canvasRef.current || !(showThreshold || showInflation))
            return;
        // Try WebGL first
        if (webglContext) {
            let animationId: number;
            let isRunning = true;
            const renderFrame = () => {
                if (!isRunning)
                    return;
                const { gl, uniforms } = webglContext;
                const canvas = canvasRef.current;
                const previewCanvas = previewCanvasRef.current;
                if (!canvas || !previewCanvas)
                    return;
                // Sync canvas sizes
                if (previewCanvas.width !== canvas.width || previewCanvas.height !== canvas.height) {
                    previewCanvas.width = canvas.width;
                    previewCanvas.height = canvas.height;
                    gl.viewport(0, 0, canvas.width, canvas.height);
                }
                try {
                    // Create texture from canvas
                    const texture = gl.createTexture();
                    gl.bindTexture(gl.TEXTURE_2D, texture);
                    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, canvas);
                    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
                    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
                    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
                    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
                    // Activate texture unit
                    gl.activeTexture(gl.TEXTURE0);
                    gl.bindTexture(gl.TEXTURE_2D, texture);
                    // Ensure we're using the correct program
                    gl.useProgram(webglContext.program);
                    // Set uniforms - check for null uniform locations
                    if (uniforms.u_image !== null)
                        gl.uniform1i(uniforms.u_image, 0);
                    if (uniforms.u_occupiedThresh !== null)
                        gl.uniform1f(uniforms.u_occupiedThresh, mapMetadata.occupied_thresh);
                    if (uniforms.u_freeThresh !== null)
                        gl.uniform1f(uniforms.u_freeThresh, mapMetadata.free_thresh);
                    if (uniforms.u_showThreshold !== null)
                        gl.uniform1f(uniforms.u_showThreshold, showThreshold ? 1.0 : 0.0);
                    if (uniforms.u_showInflation !== null)
                        gl.uniform1f(uniforms.u_showInflation, showInflation ? 1.0 : 0.0);
                    if (uniforms.u_inflationRadius !== null)
                        gl.uniform1f(uniforms.u_inflationRadius, robotRadius / mapMetadata.resolution);
                    if (uniforms.u_textureSize !== null)
                        gl.uniform2f(uniforms.u_textureSize, canvas.width, canvas.height);
                    // Debug uniform values when inflation is enabled
                    if (showInflation && Math.random() < 0.01) { // Log occasionally
                        console.log('WebGL uniforms:', {
                            showInflation: showInflation ? 1.0 : 0.0,
                            inflationRadius: robotRadius / mapMetadata.resolution,
                            textureSize: [canvas.width, canvas.height]
                        });
                    }
                    // Enable alpha blending
                    gl.enable(gl.BLEND);
                    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
                    // Render
                    gl.clearColor(0, 0, 0, 0);
                    gl.clear(gl.COLOR_BUFFER_BIT);
                    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
                    // Clean up
                    gl.deleteTexture(texture);
                }
                catch (error) {
                    console.error('WebGL rendering error:', error);
                    // Fall back to canvas rendering
                    isRunning = false;
                    drawInflationCanvas();
                }
                // Continue animation
                if (isRunning) {
                    animationId = requestAnimationFrame(renderFrame);
                }
            };
            // Start rendering
            renderFrame();
            // Cleanup function
            return () => {
                isRunning = false;
                if (animationId) {
                    cancelAnimationFrame(animationId);
                }
            };
        }
        else {
            // No WebGL, use canvas fallback
            console.log('WebGL not available, using canvas fallback for inflation visualization');
            drawInflationCanvas();
        }
    }, [webglContext, mapMetadata, showThreshold, showInflation, robotRadius, canvasVersion, drawInflationCanvas]);
    // Drawing functions
    const getMousePos = useCallback((e: React.MouseEvent<HTMLCanvasElement>) => {
        const canvas = canvasRef.current;
        if (!canvas)
            return { x: 0, y: 0 };
        const rect = canvas.getBoundingClientRect();
        const scaleX = canvas.width / rect.width;
        const scaleY = canvas.height / rect.height;
        return {
            x: (e.clientX - rect.left) * scaleX,
            y: (e.clientY - rect.top) * scaleY
        };
    }, []);
    const drawPixel = useCallback((ctx: CanvasRenderingContext2D, x: number, y: number) => {
        const region = currentTool === 'eraser' ? 'free' : currentRegion;
        const color = getRegionColor(region);
        ctx.fillStyle = color;
        if (currentTool === 'brush' || currentTool === 'eraser') {
            ctx.beginPath();
            ctx.arc(x, y, brushSize / 2, 0, Math.PI * 2);
            ctx.fill();
        }
    }, [currentRegion, currentTool, brushSize, getRegionColor]);
    const drawLine = useCallback((ctx: CanvasRenderingContext2D, x1: number, y1: number, x2: number, y2: number) => {
        const region = currentTool === 'eraser' ? 'free' : currentRegion;
        const color = getRegionColor(region);
        ctx.strokeStyle = color;
        ctx.lineWidth = brushSize;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.stroke();
    }, [currentRegion, currentTool, brushSize, getRegionColor]);
    const drawRectangle = useCallback((ctx: CanvasRenderingContext2D, x1: number, y1: number, x2: number, y2: number) => {
        const color = getRegionColor(currentRegion);
        ctx.fillStyle = color;
        ctx.fillRect(Math.min(x1, x2), Math.min(y1, y2), Math.abs(x2 - x1), Math.abs(y2 - y1));
    }, [currentRegion, getRegionColor]);
    const drawCircle = useCallback((ctx: CanvasRenderingContext2D, centerX: number, centerY: number, endX: number, endY: number) => {
        const radius = Math.sqrt(Math.pow(endX - centerX, 2) + Math.pow(endY - centerY, 2));
        const color = getRegionColor(currentRegion);
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(centerX, centerY, radius, 0, Math.PI * 2);
        ctx.fill();
    }, [currentRegion, getRegionColor]);
    const drawPolygon = useCallback((ctx: CanvasRenderingContext2D, points: {
        x: number;
        y: number;
    }[]) => {
        if (points.length < 3)
            return;
        const color = getRegionColor(currentRegion);
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.moveTo(points[0].x, points[0].y);
        for (let i = 1; i < points.length; i++) {
            ctx.lineTo(points[i].x, points[i].y);
        }
        ctx.closePath();
        ctx.fill();
    }, [currentRegion, getRegionColor]);
    // Mouse event handlers
    const handleMouseDown = useCallback((e: React.MouseEvent<HTMLCanvasElement>) => {
        // The AI clean snapshot was taken when the run started; strokes made now
        // would be silently overwritten at commit, so block drawing while busy.
        if (aiBusy)
            return;
        if (e.button !== 0)
            return; // middle button pans, right button clears polygon
        const pos = getMousePos(e);
        if (currentTool === 'polygon') {
            // Check if we're closing the polygon
            if (polygonPoints.length > 2) {
                const firstPoint = polygonPoints[0];
                const distance = Math.sqrt(Math.pow(pos.x - firstPoint.x, 2) +
                    Math.pow(pos.y - firstPoint.y, 2));
                if (distance < 10 / zoom) {
                    // Close and fill the polygon
                    const canvas = canvasRef.current;
                    if (canvas) {
                        const ctx = canvas.getContext('2d', { willReadFrequently: true })!;
                        ctx.imageSmoothingEnabled = false;
                        drawPolygon(ctx, polygonPoints);
                        setCanvasVersion(v => v + 1);
                        // Save state AFTER drawing the polygon
                        saveToHistory();
                    }
                    // Reset polygon points
                    setPolygonPoints([]);
                    return;
                }
            }
            // Add new point to polygon
            setPolygonPoints([...polygonPoints, pos]);
        }
        else {
            const canvas = canvasRef.current;
            if (!canvas)
                return;
            const ctx = canvas.getContext('2d', { willReadFrequently: true })!;
            ctx.imageSmoothingEnabled = false;
            setIsDrawing(true);
            setStartPoint(pos);
            if (currentTool === 'brush' || currentTool === 'eraser') {
                drawPixel(ctx, pos.x, pos.y);
                // Trigger WebGL update
                setCanvasVersion(v => v + 1);
            }
        }
    }, [aiBusy, currentTool, getMousePos, drawPixel, polygonPoints, drawPolygon, saveToHistory, zoom]);
    const handleMouseMove = useCallback((e: React.MouseEvent<HTMLCanvasElement>) => {
        const pos = getMousePos(e);
        setMousePos(pos);
        if (!isDrawing)
            return;
        const canvas = canvasRef.current;
        if (!canvas)
            return;
        const ctx = canvas.getContext('2d', { willReadFrequently: true })!;
        ctx.imageSmoothingEnabled = false;
        if (currentTool === 'brush' || currentTool === 'eraser') {
            if (startPoint) {
                drawLine(ctx, startPoint.x, startPoint.y, pos.x, pos.y);
                // Trigger WebGL update
                setCanvasVersion(v => v + 1);
            }
            setStartPoint(pos);
        }
    }, [isDrawing, currentTool, startPoint, getMousePos, drawLine]);
    const handleMouseLeave = useCallback(() => {
        // If we were drawing, save the state
        if (isDrawing) {
            saveToHistory();
        }
        setIsDrawing(false);
        setMousePos(null);
    }, [isDrawing, saveToHistory]);
    const handleMouseEnter = useCallback((e: React.MouseEvent<HTMLCanvasElement>) => {
        const pos = getMousePos(e);
        setMousePos(pos);
    }, [getMousePos]);
    const handleMouseUp = useCallback((e: React.MouseEvent<HTMLCanvasElement>) => {
        if (!isDrawing || !startPoint)
            return;
        const canvas = canvasRef.current;
        if (!canvas)
            return;
        const ctx = canvas.getContext('2d', { willReadFrequently: true })!;
        ctx.imageSmoothingEnabled = false;
        const pos = getMousePos(e);
        switch (currentTool) {
            case 'line':
                drawLine(ctx, startPoint.x, startPoint.y, pos.x, pos.y);
                break;
            case 'rectangle':
                drawRectangle(ctx, startPoint.x, startPoint.y, pos.x, pos.y);
                break;
            case 'circle':
                drawCircle(ctx, startPoint.x, startPoint.y, pos.x, pos.y);
                break;
        }
        // Trigger WebGL update
        setCanvasVersion(v => v + 1);
        // Save state AFTER drawing is complete
        saveToHistory();
        setIsDrawing(false);
        setStartPoint(null);
    }, [isDrawing, currentTool, startPoint, getMousePos, drawLine, drawRectangle, drawCircle, saveToHistory]);
    return (<div className={cn("flex flex-col h-full bg-white dark:bg-botbot-darker rounded-lg shadow-lg overflow-hidden", className)}>
      {/* Toolbar */}
      <div className="flex flex-wrap items-center gap-2 p-4 bg-gray-50 dark:bg-botbot-dark border-b border-gray-200 dark:border-botbot-border overflow-x-auto">
        {/* Robot map operations */}
        <div className="flex items-center gap-2 pr-4 border-r border-gray-300 dark:border-botbot-border flex-shrink-0">
          <button onClick={handleReloadFromRobot} disabled={!isConnected || rosBusy} className={cn("flex items-center gap-2 px-3 py-2 text-sm rounded-md transition-colors", isConnected && !rosBusy
            ? "bg-primary text-white hover:bg-primary/90"
            : "bg-gray-300 dark:bg-gray-700 text-gray-500 dark:text-gray-400 cursor-not-allowed")} title="Reload the map from the robot (discards unsaved edits)">
            {rosStatus === 'loading' ? <Loader2 className="w-4 h-4 animate-spin"/> : <RefreshCw className="w-4 h-4"/>}
            Reload from Robot
          </button>
          <div className="flex items-center gap-2">
            <button onClick={() => setShowSaveConfirm(true)} disabled={!isConnected || rosBusy || !mapLoaded} className={cn("flex items-center gap-2 px-3 py-2 text-sm rounded-md transition-colors", isConnected && !rosBusy && mapLoaded
            ? "bg-green-600 text-white hover:bg-green-700"
            : "bg-gray-300 dark:bg-gray-700 text-gray-500 dark:text-gray-400 cursor-not-allowed")} title="Save the edited map to the robot">
              {rosBusy && rosStatus !== 'loading' ? <Loader2 className="w-4 h-4 animate-spin"/> : <Save className="w-4 h-4"/>}
              {rosStatus === 'publishing' || rosStatus === 'saving' ? 'Saving…' : rosStatus === 'reloading' ? 'Applying…' : 'Save to Robot'}
            </button>
            <button onClick={handleRestoreBackup} disabled={!isConnected || rosBusy} className={cn("flex items-center gap-2 px-3 py-2 text-sm rounded-md transition-colors", isConnected && !rosBusy
            ? "bg-amber-600 text-white hover:bg-amber-700"
            : "bg-gray-300 dark:bg-gray-700 text-gray-500 dark:text-gray-400 cursor-not-allowed")} title="Restore the map from the backup made before the last save">
              <History className="w-4 h-4"/>
              Restore Backup
            </button>
            <button onClick={performUndo} disabled={historyIndex <= 0} className={cn("flex items-center gap-2 px-3 py-2 text-sm rounded-md transition-colors", historyIndex > 0
            ? "bg-blue-600 text-white hover:bg-blue-700"
            : "bg-gray-300 dark:bg-gray-700 text-gray-500 dark:text-gray-400 cursor-not-allowed")} title="Undo last action (Ctrl+Z)">
              <Undo className="w-4 h-4"/>
              Undo
            </button>
            <button onClick={performRedo} disabled={historyIndex >= history.length - 1} className={cn("flex items-center gap-2 px-3 py-2 text-sm rounded-md transition-colors", historyIndex < history.length - 1
            ? "bg-blue-600 text-white hover:bg-blue-700"
            : "bg-gray-300 dark:bg-gray-700 text-gray-500 dark:text-gray-400 cursor-not-allowed")} title="Redo last action (Ctrl+Y)">
              <Redo className="w-4 h-4"/>
              Redo
            </button>
            
          </div>
        </div>
        
        {/* Drawing tools */}
        <div className="flex items-center gap-1">
          <button onClick={() => setCurrentTool('brush')} className={cn("p-2 rounded-md transition-colors", currentTool === 'brush' ? "bg-primary text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")} title="Brush tool">
            <Brush className="w-4 h-4"/>
          </button>
          <button onClick={() => setCurrentTool('eraser')} className={cn("p-2 rounded-md transition-colors", currentTool === 'eraser' ? "bg-primary text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")} title="Eraser tool">
            <Eraser className="w-4 h-4"/>
          </button>
          <button onClick={() => setCurrentTool('line')} className={cn("p-2 rounded-md transition-colors", currentTool === 'line' ? "bg-primary text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")} title="Line tool">
            <Minus className="w-4 h-4"/>
          </button>
          <button onClick={() => setCurrentTool('rectangle')} className={cn("p-2 rounded-md transition-colors", currentTool === 'rectangle' ? "bg-primary text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")} title="Rectangle tool">
            <Square className="w-4 h-4"/>
          </button>
          <button onClick={() => setCurrentTool('circle')} className={cn("p-2 rounded-md transition-colors", currentTool === 'circle' ? "bg-primary text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")} title="Circle tool">
            <Circle className="w-4 h-4"/>
          </button>
          <button onClick={() => setCurrentTool('polygon')} className={cn("p-2 rounded-md transition-colors", currentTool === 'polygon' ? "bg-primary text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")} title="Polygon tool - Draw custom shapes">
            <Hexagon className="w-4 h-4"/>
          </button>
        </div>
        
        {/* Brush size */}
        <div className="flex items-center gap-2 px-4 border-x border-gray-300 dark:border-botbot-border">
          <label className="text-sm font-medium">Size:</label>
          <input type="range" min="1" max="50" value={brushSize} onChange={(e) => setBrushSize(Number(e.target.value))} className="w-24"/>
          <span className="text-sm text-gray-600 dark:text-gray-400 w-8">{brushSize}</span>
        </div>
        
        {/* Region selector */}
        <div className="flex items-center gap-2">
          <label className="text-sm font-medium">Region:</label>
          <div className="flex gap-1">
            <button onClick={() => setCurrentRegion('occupied')} className={cn("px-3 py-1 text-sm rounded-md transition-colors", currentRegion === 'occupied' ? "bg-black text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")}>
              Occupied
            </button>
            <button onClick={() => setCurrentRegion('free')} className={cn("px-3 py-1 text-sm rounded-md transition-colors", currentRegion === 'free' ? "bg-white text-black border border-gray-300" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")}>
              Free
            </button>
            <button onClick={() => setCurrentRegion('unknown')} className={cn("px-3 py-1 text-sm rounded-md transition-colors", currentRegion === 'unknown' ? "bg-gray-500 text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")}>
              Unknown
            </button>
          </div>
        </div>
        
        {/* View options */}
        <div className="flex items-center gap-2 ml-auto">
          <button onClick={() => setShowThreshold(!showThreshold)} className={cn("p-2 rounded-md transition-colors", showThreshold ? "bg-primary text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")} title="Toggle threshold visualization">
            {showThreshold ? <Eye className="w-4 h-4"/> : <EyeOff className="w-4 h-4"/>}
          </button>
          <button onClick={() => {
            const newState = !showInflation;
            setShowInflation(newState);
            if (newState) {
                console.log('Inflation enabled:', {
                    robotRadius,
                    resolution: mapMetadata.resolution,
                    inflationPixels: robotRadius / mapMetadata.resolution,
                    thresholds: { occupied: mapMetadata.occupied_thresh, free: mapMetadata.free_thresh },
                    webglContext: !!webglContext,
                    canvas: !!canvasRef.current,
                    previewCanvas: !!previewCanvasRef.current
                });
            }
            else {
                console.log('Inflation disabled');
            }
            // Force canvas update
            setCanvasVersion(v => v + 1);
        }} className={cn("p-2 rounded-md transition-colors", showInflation ? "bg-primary text-white" : "bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80")} title="Toggle inflation visualization">
            <Layers className="w-4 h-4"/>
          </button>
        </div>
      </div>
      
      {/* Canvas area */}
      <div className="flex-1 relative overflow-hidden bg-gray-100 dark:bg-botbot-darkest">
        {(!isConnected || !mapLoaded) && (<div className="absolute inset-0 z-30 flex flex-col items-center justify-center gap-3 bg-gray-100/90 dark:bg-botbot-darkest/90 text-gray-600 dark:text-gray-300">
            {!isConnected ? (<>
                <WifiOff className="w-10 h-10"/>
                <span className="text-sm font-medium">Connect to a robot to edit its map</span>
              </>) : rosStatus === 'loading' ? (<>
                <Loader2 className="w-10 h-10 animate-spin"/>
                <span className="text-sm font-medium">Loading map from robot…</span>
              </>) : (<>
                <span className="text-sm font-medium">Could not load the map from the robot</span>
                <button onClick={handleLoadFromRobot} className="flex items-center gap-2 px-3 py-2 text-sm bg-primary text-white rounded-md hover:bg-primary/90 transition-colors">
                  <RefreshCw className="w-4 h-4"/>
                  Retry
                </button>
              </>)}
          </div>)}
        <div ref={containerRef} className="absolute inset-0 overflow-auto flex" onMouseDown={handlePanMouseDown} onAuxClick={(e) => e.preventDefault()}>
          {/* m-auto centers the map when it is smaller than the viewport and
            collapses when it overflows, keeping all edges scroll-reachable */}
          <div className="relative m-auto shrink-0" style={{ width: mapSize.w * zoom, height: mapSize.h * zoom }}>
            <canvas ref={canvasRef} width={800} height={600} className="outline outline-1 outline-gray-300 dark:outline-botbot-border bg-white" onMouseDown={handleMouseDown} onMouseMove={handleMouseMove} onMouseUp={handleMouseUp} onMouseLeave={handleMouseLeave} onMouseEnter={handleMouseEnter} onContextMenu={(e) => {
            e.preventDefault();
            if (currentTool === 'polygon') {
                setPolygonPoints([]);
            }
        }} style={{
            imageRendering: 'pixelated',
            width: '100%',
            height: '100%',
            // Shape tools use the native crosshair so the exact start pixel
            // is always visible; brush/eraser keep the drawn size preview.
            cursor: currentTool === 'brush' || currentTool === 'eraser' ? 'none' : 'crosshair'
        }}/>
            {(showThreshold || showInflation) && (<canvas ref={previewCanvasRef} width={800} height={600} className="absolute top-0 left-0 pointer-events-none z-10" style={{
                imageRendering: 'pixelated',
                width: '100%',
                height: '100%',
                opacity: showInflation ? 0.9 : 0.6,
                mixBlendMode: 'normal'
            }}/>)}
            {/* Tool preview canvas */}
            <canvas ref={toolPreviewCanvasRef} width={800} height={600} className="absolute top-0 left-0 pointer-events-none z-20" style={{
            imageRendering: 'auto',
            width: '100%',
            height: '100%'
        }}/>
          </div>
        </div>
        
        {/* Zoom controls */}
        <div className="absolute bottom-4 right-4 flex flex-col gap-2">
          <button onClick={() => {
            const rect = containerRef.current?.getBoundingClientRect();
            if (rect)
                zoomAtPoint(1.2, rect.left + rect.width / 2, rect.top + rect.height / 2);
        }} className="p-2 bg-white dark:bg-botbot-dark rounded-md shadow-md hover:bg-gray-100 dark:hover:bg-botbot-border transition-colors">
            <ZoomIn className="w-4 h-4"/>
          </button>
          <button onClick={() => {
            const rect = containerRef.current?.getBoundingClientRect();
            if (rect)
                zoomAtPoint(1 / 1.2, rect.left + rect.width / 2, rect.top + rect.height / 2);
        }} className="p-2 bg-white dark:bg-botbot-dark rounded-md shadow-md hover:bg-gray-100 dark:hover:bg-botbot-border transition-colors">
            <ZoomOut className="w-4 h-4"/>
          </button>
          <button onClick={() => fitToContainer(mapSize.w, mapSize.h)} className="p-2 bg-white dark:bg-botbot-dark rounded-md shadow-md hover:bg-gray-100 dark:hover:bg-botbot-border transition-colors">
            <RotateCcw className="w-4 h-4"/>
          </button>
        </div>
      </div>
      
      {/* Status bar */}
      <div className="px-4 py-2 bg-gray-50 dark:bg-botbot-dark border-t border-gray-200 dark:border-botbot-border text-sm text-gray-600 dark:text-gray-400">
        <div className="flex items-center gap-4 flex-wrap">
          <span>Resolution: {mapMetadata.resolution}m/pixel</span>
          <span>Origin: [{mapMetadata.origin.join(', ')}]</span>
          <span>Occupied: &lt;{mapMetadata.occupied_thresh}</span>
          <span>Free: &gt;{mapMetadata.free_thresh}</span>
          {currentTool === 'polygon' && (<span className="ml-auto text-primary font-medium">
              {polygonPoints.length === 0
                ? "Click to start drawing a polygon"
                : polygonPoints.length < 3
                    ? `Add ${3 - polygonPoints.length} more point${3 - polygonPoints.length > 1 ? 's' : ''} to close`
                    : "Click near the first point to close, or press ESC/right-click to cancel"}
            </span>)}
          {showInflation && (<div className="flex items-center gap-2 ml-auto">
              <span>Robot radius:</span>
              <input type="number" value={robotRadius} onChange={(e) => setRobotRadius(Number(e.target.value))} className="w-20 px-2 py-1 bg-white dark:bg-botbot-darker border border-gray-300 dark:border-botbot-border rounded" step="0.1" min="0.1" max="5.0"/>
              <span>m</span>
              <span className="text-xs text-gray-500">(Inflation: {Math.round(robotRadius / mapMetadata.resolution)}px)</span>
            </div>)}
        </div>
      </div>

      {/* Save confirmation dialog */}
      {showSaveConfirm && (<div className="fixed inset-0 z-50 flex items-center justify-center bg-black/50" onClick={() => setShowSaveConfirm(false)}>
          <div className="w-full max-w-md mx-4 p-6 bg-white dark:bg-botbot-darker rounded-lg shadow-xl" onClick={(e) => e.stopPropagation()}>
            <h3 className="text-lg font-semibold mb-2">Save map to robot?</h3>
            <p className="text-sm text-gray-600 dark:text-gray-400 mb-1">
              This overwrites the map the robot is currently using
              {robotMapPath ? <>: <span className="font-mono text-xs break-all">{robotMapPath}</span></> : '.'}
            </p>
            <p className="text-sm text-gray-600 dark:text-gray-400 mb-4">
              A backup of the current map is saved on the robot first (replacing any previous backup — use Restore Backup to go back one step), and the new map is applied live.
            </p>
            <div className="flex justify-end gap-2">
              <button onClick={() => setShowSaveConfirm(false)} className="px-4 py-2 text-sm rounded-md bg-gray-200 dark:bg-botbot-border hover:bg-gray-300 dark:hover:bg-botbot-border/80 transition-colors">
                Cancel
              </button>
              <button onClick={handleSaveToRobot} className="px-4 py-2 text-sm rounded-md bg-green-600 text-white hover:bg-green-700 transition-colors">
                Save to Robot
              </button>
            </div>
          </div>
        </div>)}
    </div>);
}
