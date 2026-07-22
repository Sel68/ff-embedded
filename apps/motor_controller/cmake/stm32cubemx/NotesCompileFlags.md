Explanation of compiler flags

1. -mthumb:
      ARM processors have 2 instruction sets
        a. 32-bit ARM instructions
        b. 16-bit THUMB instructions
      Cortex-M0 ONLY supports the THUMB instruction set

      * This flag tells the compiler to output highly compact 16-bit instructions

2. -fdata-sections and -ffunction-sections:
      Compiler usually groups all functions in one big block. If some functions are unused, they still take flash
      These flags put every single function and variable into its own section
      Linker drops UNUSED functions using --gc-sections

3. -Ofast:
      -O3. Aggressive loop unrolling, function inlining. Ignores strict math standards

4. -flto:
      Link-time optimization. Normally, file are compiled one-by-one. If Motor.cpp calls an inline function, then Main.cpp cannot
      inline it. With -flo, compiler optimizes across ALL files at link time, allowing it to inline my ControlStep directly to 
      main loop

5. -fstack-usage:
      Generates a .su file for each compilation unit, telling how much SRAM each function uses. Uses to prevent stack overflow

6. -fno-rtti:
      Disable run-time type information, saving massive flash. HOW???

7. -fno-exceptions:
      Disables throw/try/catch

# no-threadsafe-statics: There will be no threading safety for static member variable of a function
# no-use-cxa-atexit: Do not use destructors on exit. There won't be any destructor code for global objects!
# inline-functions: Force inlines the functions that we label as FORCE_INLINE