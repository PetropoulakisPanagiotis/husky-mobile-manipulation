# Gazebo / Ignition --- Friction Source & SDF Version Debug README

This README is to:

1.  Finding the **correct installed Gazebo / Ignition / SDFormat
    versions**
2.  Matching those versions to the **correct source branches /
    packages**
3.  Finding friction definitions in **SDFormat**
4.  Finding the actual friction implementation in the **physics engine**
5.  Using the **correct SDF friction structure**

------------------------------------------------------------------------

## 1. Always Identify Installed Versions First

Before reading documentation or source code, determine exactly which
versions are installed.

``` bash
apt list --installed 2>/dev/null | grep -E "ignition|gz-|sdformat|physics"
```

A more targeted check:

``` bash
dpkg -l | grep -E "ignition-gazebo|ignition-physics|sdformat"
```

Example installation:

``` text
ignition-gazebo6   → 6.17.0
ignition-physics5  → 5.3.2
sdformat12         → 12.8.0
```

This corresponds to the **Gazebo Fortress** generation.

Therefore, when inspecting source, use the matching versions:

``` text
Gazebo / Sim       → ignition-gazebo6
Physics            → ignition-physics5
SDFormat           → sdformat12
```

Do **not** blindly use documentation or source from newer `gz-*`
releases. Friction support and parsing can differ between versions.

------------------------------------------------------------------------

## 2. SDFormat vs Physics Engine

Keep this distinction in mind:

``` text
SDFormat
   ↓
Defines what XML/SDF elements are valid

Physics engine
   ↓
Determines what those parameters actually do
```

In other words:

> **A tag existing in the SDF schema does NOT guarantee that the
> selected physics backend actually uses it.**

For friction debugging, inspect both.

------------------------------------------------------------------------

## 3. Check the SDF Version Used by the World / Model

Look at the beginning of the `.sdf` file:

``` xml
<sdf version="1.8">
```

For example:

``` bash
head -n 10 my_world.sdf
```

or:

``` bash
grep -Rni '<sdf version=' .
```

If the file declares:

``` xml
<sdf version="1.8">
```

then inspect the corresponding SDFormat schema:

``` text
sdf/1.8/
```

Do not assume that the installed `sdformat12` package means the SDF
document itself necessarily declares version `1.12`.

These are different version concepts:

``` text
sdformat12 package
        ≠
SDF XML version 1.12
```

------------------------------------------------------------------------

## 4. Find Friction Definitions in SDFormat

Obtain / enter the source tree corresponding to your installed SDFormat
version.

Then inspect:

``` bash
cd sdformat*
```

For an SDF 1.8 document:

``` bash
grep -Rni "friction" sdf/1.8/surface.sdf
grep -Rni "torsional" sdf/1.8/surface.sdf
grep -Rni "mu" sdf/1.8/surface.sdf
```

You can also inspect the complete file:

``` bash
less sdf/1.8/surface.sdf
```

### Important friction elements

Look for:

``` text
<mu>
<mu2>
<friction>
<friction2>
<torsional>
<coefficient>
<surface_radius>
```

In particular:

``` text
<mu>, <mu2>
    → sliding friction parameters in the <ode> block

<friction>, <friction2>
    → Bullet-specific sliding friction parameters

<coefficient>
    → torsional friction coefficient
```

The schema tells you:

> **What SDF allows and where the element belongs.**

It does not, by itself, prove that DART, Bullet, or another backend
implements that parameter.

------------------------------------------------------------------------

## 5. Inspect the Actual Physics Implementation

For the Fortress-era setup:

``` text
ignition-physics5
```

Download its source:

``` bash
apt source ignition-physics5
```

Then enter the downloaded source directory:

``` bash
cd ignition-physics5-*
```

Search globally for friction-related implementation:

``` bash
grep -Rni "friction" .
grep -Rni "torsional" .
```

Useful additional searches:

``` bash
grep -Rni "mu2" .
grep -Rni "surface_radius" .
grep -Rni "coefficient" .
```

If you specifically use DART, narrow the search to DART-related code:

``` bash
find . -iname '*dart*'
```

Then search the relevant directories:

``` bash
grep -Rni "friction" <dart-directory>
grep -Rni "torsional" <dart-directory>
```

The goal is to determine whether a parameter is merely **parsed** or
actually passed into / used by the physics backend.

------------------------------------------------------------------------

## 6. Correct SDF Friction Structure

Do **not** place the torsional coefficient directly under `<friction>`
like this:

``` xml
<friction>
  <coefficient>2.0</coefficient>
</friction>
```

The torsional coefficient belongs inside `<torsional>`.

Use:

``` xml
<friction>

  <torsional>
    <coefficient>2.0</coefficient>
  </torsional>

  <ode>
    <mu>2.0</mu>
    <mu2>2.0</mu2>
  </ode>

</friction>
```

In context:

``` xml
<collision name="wheel_collision">
  <geometry>
    <!-- wheel geometry -->
  </geometry>

  <surface>
    <friction>

      <torsional>
        <coefficient>2.0</coefficient>
      </torsional>

      <ode>
        <mu>2.0</mu>
        <mu2>2.0</mu2>
      </ode>

    </friction>
  </surface>
</collision>
```

------------------------------------------------------------------------

## 7. Quick Debug Workflow

Whenever friction behavior looks suspicious, follow this order.

### Step 1 --- Installed versions

``` bash
apt list --installed 2>/dev/null | grep -E "ignition|gz-|sdformat|physics"
```

### Step 2 --- SDF document version

``` bash
grep -Rni '<sdf version=' .
```

Example:

``` xml
<sdf version="1.8">
```

### Step 3 --- Check the matching SDFormat schema

``` bash
grep -Rni "friction" sdf/1.8/surface.sdf
grep -Rni "torsional" sdf/1.8/surface.sdf
grep -Rni "mu" sdf/1.8/surface.sdf
```

### Step 4 --- Inspect physics source

``` bash
apt source ignition-physics5
cd ignition-physics5-*

grep -Rni "friction" .
grep -Rni "torsional" .
```

### Step 5 --- Verify the SDF nesting

Expected structure:

``` text
<surface>
└── <friction>
    ├── <torsional>
    │   └── <coefficient>
    │
    └── <ode>
        ├── <mu>
        └── <mu2>
```

------------------------------------------------------------------------


**Never conclude that a friction parameter works simply because the SDF
parser accepts it.**
