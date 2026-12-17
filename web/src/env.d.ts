declare module "occt-import-js" {
  interface StepModule {
    locateFile?: (file: string) => string;
  }
  export default function occtimportjs(module?: StepModule): Promise<{
    ReadStepFile(content: Uint8Array, params: object | null): {
      success: boolean;
      meshes: Array<{
        color?: number[] | null;
        brep_faces?: Array<{ first: number; last: number; color?: number[] | null }>;
        attributes: {
          position: { array: number[] };
          normal?: { array: number[] };
        };
        index: { array: number[] };
      }>;
    };
  }>;
}

declare module "*.wasm?url" {
  const url: string;
  export default url;
}

declare module "*.vue" {
  import type { DefineComponent } from "vue";
  const component: DefineComponent<object, object, unknown>;
  export default component;
}
