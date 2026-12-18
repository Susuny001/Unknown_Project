"use strict";
importScripts("./runtime.js" + self.location.search);
let python, execute;
self.onmessage = async ({data}) => {
  try {
    if (data.modules) {
      python = await loadFlatbreadRuntime(data.modules);
      python.runPython("import json,sys\nsys.path.insert(0,'/home/pyodide')\nfrom flatbread_official import run_chunk\ndef encode(q,start,end):\n return json.dumps(run_chunk((q,start,end)))");
      execute = python.globals.get("encode");
      self.postMessage({ready:true});
    } else {
      self.postMessage({row:JSON.parse(execute(...data.job))});
    }
  } catch(error) { self.postMessage({error:String(error)}); }
};
