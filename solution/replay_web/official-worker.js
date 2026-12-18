"use strict";
let python, execute;
self.onmessage = async ({data}) => {
  try {
    if (data.modules) {
      const runtime = "https://cdn.jsdelivr.net/pyodide/v0.27.7/full/";
      importScripts(runtime + "pyodide.js");
      python = await loadPyodide({indexURL: runtime});
      await python.loadPackage("numpy");
      for (const [name, source] of Object.entries(data.modules)) {
        if (!/^flatbread_[a-z]+\.py$/.test(name)) throw new Error("Invalid module");
        python.FS.writeFile("/home/pyodide/" + name, source);
      }
      python.runPython("import json,sys\nsys.path.insert(0,'/home/pyodide')\nfrom flatbread_official import run_chunk\ndef encode(q,start,end):\n return json.dumps(run_chunk((q,start,end)))");
      execute = python.globals.get("encode");
      self.postMessage({ready:true});
    } else {
      self.postMessage({row:JSON.parse(execute(...data.job))});
    }
  } catch(error) { self.postMessage({error:String(error)}); }
};
