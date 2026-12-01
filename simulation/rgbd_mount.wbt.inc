  frontExtension [
    Pose {
      translation 0 0.17 -0.32
      rotation -0.633686119 0.633691286 0.443708526 2.306360895
      children [
        Camera {
          name "semanticspot rgbd color"
          width 320
          height 240
          fieldOfView 1.22173
          near 0.05
        }
        RangeFinder {
          name "semanticspot rgbd depth"
          width 320
          height 240
          fieldOfView 1.22173
          near 0.05
          minRange 0.10
          maxRange 8
        }
      ]
    }
  ]
