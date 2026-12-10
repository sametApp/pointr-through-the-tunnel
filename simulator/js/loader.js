/**
 * Offline <script>-tag data loader for simulator/data/index.js, drives/<route_id>.js, and scenarios/<id>.js.
 * Works identically over file://, http://, and https:// with zero fetch/network calls.
 */

const inFlightScenarios = new Map();
const inFlightDrives = new Map();

/**
 * Resolve an already-loaded scenario bundle from the global namespace.
 * @param {string} id
 * @param {object} [root]
 * @returns {object | null}
 */
export function resolveFromGlobal(id, root = globalThis) {
  return root?.__TUNNEL_DATA__?.scenarios?.[id] ?? null;
}

/**
 * Resolve an already-loaded v2.0 drive bundle from the global namespace.
 * @param {string} routeId
 * @param {object} [root]
 * @returns {object | null}
 */
export function resolveDriveFromGlobal(routeId, root = globalThis) {
  return root?.__TUNNEL_DATA__?.drives?.[routeId] ?? null;
}

/**
 * Build the relative script path for a scenario entry or scenario ID.
 * @param {string | { id: string, js?: string }} entryOrId
 * @returns {string}
 */
export function buildScenarioUrl(entryOrId) {
  if (typeof entryOrId === "string") {
    return `data/scenarios/${entryOrId}.js`;
  }
  if (entryOrId && typeof entryOrId.js === "string" && entryOrId.js.length > 0) {
    const clean = entryOrId.js.replace(/^\/+/, "");
    return clean.startsWith("data/") ? clean : `data/${clean}`;
  }
  return `data/scenarios/${entryOrId.id}.js`;
}

/**
 * Build the relative script path for a route entry or route ID.
 * @param {string | { route_id: string, drive_js?: string }} routeEntryOrId
 * @returns {string}
 */
export function buildDriveUrl(routeEntryOrId) {
  if (typeof routeEntryOrId === "string") {
    return `data/drives/${routeEntryOrId}.js`;
  }
  if (routeEntryOrId && typeof routeEntryOrId.drive_js === "string" && routeEntryOrId.drive_js.length > 0) {
    const clean = routeEntryOrId.drive_js.replace(/^\/+/, "");
    return clean.startsWith("data/") ? clean : `data/${clean}`;
  }
  return `data/drives/${routeEntryOrId.route_id}.js`;
}

/**
 * Read the preloaded scenario index from window.__TUNNEL_DATA__.index.
 * @returns {{ schema_version?: string, defaults?: object, routes: Array, scenarios: Array }}
 */
export function getIndex() {
  const index = globalThis.__TUNNEL_DATA__?.index;
  if (!index || !Array.isArray(index.routes) || !Array.isArray(index.scenarios)) {
    throw new Error(
      "Scenario index missing. Ensure simulator/data/index.js is present (run `python -m tunnel_pos export`)."
    );
  }
  if (index.routes.length === 0 || index.scenarios.length === 0) {
    throw new Error("Scenario index is empty. Export at least one scenario before running the simulator.");
  }
  return index;
}

/**
 * Load a v2.0 drive bundle on demand via <script> injection with caching & in-flight dedup.
 * @param {string | { route_id: string, drive_js?: string }} routeEntryOrId
 * @returns {Promise<object>}
 */
export function loadDrive(routeEntryOrId) {
  const routeId = typeof routeEntryOrId === "string" ? routeEntryOrId : routeEntryOrId?.route_id;
  if (!routeId) {
    return Promise.reject(new Error("Invalid route identifier."));
  }

  const cached = resolveDriveFromGlobal(routeId);
  if (cached) {
    return Promise.resolve(cached);
  }

  if (inFlightDrives.has(routeId)) {
    return inFlightDrives.get(routeId);
  }

  const url = buildDriveUrl(routeEntryOrId);
  const promise = new Promise((resolve, reject) => {
    const script = document.createElement("script");
    script.src = url;
    script.async = true;

    script.onload = () => {
      inFlightDrives.delete(routeId);
      const drive = resolveDriveFromGlobal(routeId);
      if (drive) {
        resolve(drive);
      } else {
        script.remove();
        reject(new Error(`Loaded ${url}, but drive "${routeId}" was not registered.`));
      }
    };

    script.onerror = () => {
      inFlightDrives.delete(routeId);
      script.remove();
      reject(new Error(`Failed to load drive script: ${url}`));
    };

    (document.head || document.documentElement).appendChild(script);
  });

  inFlightDrives.set(routeId, promise);
  return promise;
}

/**
 * Load a v1.0 scenario bundle on demand via <script> injection and cache it.
 * @param {string | { id: string, js?: string }} entryOrId
 * @returns {Promise<object>}
 */
export function loadScenario(entryOrId) {
  const id = typeof entryOrId === "string" ? entryOrId : entryOrId?.id;
  if (!id) {
    return Promise.reject(new Error("Invalid scenario identifier."));
  }

  const cached = resolveFromGlobal(id);
  if (cached) {
    return Promise.resolve(cached);
  }

  if (inFlightScenarios.has(id)) {
    return inFlightScenarios.get(id);
  }

  const url = buildScenarioUrl(entryOrId);
  const promise = new Promise((resolve, reject) => {
    const script = document.createElement("script");
    script.src = url;
    script.async = true;

    script.onload = () => {
      inFlightScenarios.delete(id);
      const bundle = resolveFromGlobal(id);
      if (bundle) {
        resolve(bundle);
      } else {
        script.remove();
        reject(new Error(`Loaded ${url}, but scenario "${id}" was not registered.`));
      }
    };

    script.onerror = () => {
      inFlightScenarios.delete(id);
      script.remove();
      reject(new Error(`Failed to load scenario script: ${url}`));
    };

    (document.head || document.documentElement).appendChild(script);
  });

  inFlightScenarios.set(id, promise);
  return promise;
}
