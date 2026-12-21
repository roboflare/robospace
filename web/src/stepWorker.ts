import occtimportjs from "occt-import-js";
import wasmUrl from "occt-import-js/dist/occt-import-js.wasm?url";

interface StepMesh {
  name?: string;
  color?: number[] | null;
  brep_faces?: Array<{ first: number; last: number; color?: number[] | null }>;
  attributes: {
    position: { array: ArrayLike<number> };
    normal?: { array: ArrayLike<number> };
  };
  index: { array: ArrayLike<number> };
}

self.onmessage = (event: MessageEvent<ArrayBuffer>) => {
  void occtimportjs({
    locateFile: (file: string) => (file.endsWith(".wasm") ? wasmUrl : file),
  })
    .then((occt) =>
      occt.ReadStepFile(new Uint8Array(event.data), {
        linearUnit: "millimeter",
        linearDeflectionType: "bounding_box_ratio",
        linearDeflection: 0.002,
        angularDeflection: 0.5,
      }),
    )
    .then((result) => {
      const meshes: StepMesh[] = result.success ? result.meshes : [];
      self.postMessage({ meshes });
    })
    .catch((error: unknown) => {
      self.postMessage({ meshes: [], error: String(error) });
    });
};
