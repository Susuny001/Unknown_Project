"use strict";

// Pages serves the verified runtime next to the worker. Local lightweight
// builds can still use the CDN. Current strategies need only the stdlib.
async function loadFlatbreadRuntime(modules) {
  const hosts = ["https://fastly.jsdelivr.net/pyodide/v0.27.7/full/",
                 "https://cdn.jsdelivr.net/pyodide/v0.27.7/full/"];
  if (new URL(self.location.href).searchParams.has("local")) {
    hosts.unshift(new URL("./pyodide-0.27.7/", self.location.href).href);
  }
  let failure;
  for (const indexURL of hosts) {
    try {
      importScripts(indexURL + "pyodide.js");
      const python = await loadPyodide({ indexURL });
      if (Object.values(modules).some(source => /^\s*(from|import)\s+numpy\b/m.test(source))) {
        await python.loadPackage("numpy");
      }
      for (const [name, source] of Object.entries(modules)) {
        if (!/^flatbread_[a-z]+\.py$/.test(name)) throw new Error("Invalid module");
        python.FS.writeFile("/home/pyodide/" + name, source);
      }
      return python;
    } catch (error) {
      failure = error;
    }
  }
  throw new Error(`模拟器加载失败，请重试。（${failure?.message || "运行环境不可用"}）`);
}
