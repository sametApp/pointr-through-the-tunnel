/**
 * Offline <script>-tag data loader for simulator/data/index.js and scenarios/<id>.js.
 * Works identically over file:// and http:// with zero fetch/network calls.
 */

const inFlight = new Map();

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
 * Read the preloaded scenario index from window.__TUNNEL_DATA__.index.
 * @returns {{ routes: Array, scenarios: Array }}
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
 * Load a scenario bundle on demand via <script> injection and cache it.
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

  if (inFlight.has(id)) {
    return inFlight.get(id);
  }

  const url = buildScenarioUrl(entryOrId);
  const promise = new Promise((resolve, reject) => {
    const script = document.createElement("script");
    script.src = url;
    script.async = true;

    script.onload = () => {
      inFlight.delete(id);
      const bundle = resolveFromGlobal(id);
      if (bundle) {
        resolve(bundle);
      } else {
        script.remove();
        reject(new Error(`Loaded ${url}, but scenario "${id}" was not registered.`));
      }
    };

    script.onerror = () => {
      inFlight.delete(id);
      script.remove();
      reject(new Error(`Failed to load scenario script: ${url}`));
    };

    (document.head || document.documentElement).appendChild(script);
  });

  inFlight.set(id, promise);
  return promise;
}
