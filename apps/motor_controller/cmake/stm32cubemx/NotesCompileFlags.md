Explanation of compiler flags

1. -mthumb:
      ARM processors have 2 instruction sets
        a) 32-bit ARM instructions
        b) 16-bit THUMB instructions
      Cortex-M0 ONLY supports the THUMB instruction set

      * This flag tells the compiler to output highly compact 16-bit instructions

2. -fdata-sections and -ffunction-sections:
      