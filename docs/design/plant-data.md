# Plant knowledge data (vg_data)

Status: Accepted · Updated: 2026-12-07 (the eight decisions as recommended;
step 1's records in vg_data #1: 37 taxa from four extension publications)

## Summary

A separate repository, **vg_data**, holds what Victory Garden knows about
plants: species and cultivars, what they need, which grow well together,
pests and diseases, and organic remedies. Every claim cites its source and
says how strong the evidence is. It's written as plain text files (YAML),
checked automatically, and released as one versioned JSON file that
vg_core and every app read. Its first job is the garden model's phase 3:
"Tomatoes in Bed 1: 6.4 h of sun a day June-August: enough."

## What exists now (2026-12-07)

- **The garden's places** ([garden-model.md](garden-model.md),
  [pipeline/garden.md](../pipeline/garden.md)): beds, containers and
  borders in the site frame, drawn on the phone's map or marked in the
  yard, each with its sun on every month's 15th (p10/p50/p90 across it),
  its class, its sky view, and how well it's mapped. What phase 3 checks a
  plant's needs against is there.
- **Sun by month over the site** (stage 4), shaded by the surface, the
  walls, the canopy (as seen: full leaf until 4.5 knows the seasons) and
  the skyline.
- **The vg_data repository** exists (`jlizewski/vg_data`) with one commit:
  a README (in UTF-16, to be rewritten as UTF-8).
- **No SQLite anywhere**: the garden stores an edit log (garden-model.md,
  decision 2). **yaml-cpp is already a vg_core dependency** (the settings),
  and it reads JSON too.

## Why a separate repository

- **Different work, different people.** Adding a cultivar or checking a
  remedy is horticulture, not C++. Reviewers of data don't need to build the
  code, and the reverse.
- **Different pace.** Data improves weekly; vg_core releases slowly. Apps can
  update the dataset without an app update.
- **Different license.** Code is Apache-2.0; data gets a data license
  (decision 8), and keeping them apart keeps that clean.
- **Every app uses it.** The phone, VG Home and the robot all read the same
  release.

## Goals

- Facts needed for priorities 2-4: light, timing, frost tolerance, spacing,
  water, companions, pests, diseases, organic remedies.
- **A source for every claim**, and an evidence level, so the app can be
  honest about how sure it is
  ([decisions.md](../decisions.md#d3-precise-results-simplified-only-for-display)).
- Organic only, US first ([decisions.md](../decisions.md#d4-organic-only-remedies-us-first)).
- Numbers in SI with ranges, not single values, wherever the sources
  disagree or plants vary.

## Non-goals

- Being an encyclopedia. Only what VG reasons with.
- Images for training health models (their own home, with priority 3).
- Prose care guides. Short structured facts with citations; the app writes
  the sentences.

## What's in it

```
vg_data/
  schema/          JSON Schema for every record type
  taxa/            one YAML file per species, cultivars inside
  relations/       companion and antagonist pairs
  problems/        pests, diseases, disorders
  remedies/        organic treatments, linked to problems
  regions/         how hardiness zones and frost dates are looked up
  sources/         bibliography: one entry per source, cited by id
  tools/           validate, build, release (Python)
  LICENSE, README.md, CONTRIBUTING.md
```

### Taxa

Identified by scientific name, with stable slug ids, and cross-referenced to
USDA PLANTS symbols and GBIF ids so records can be checked against outside
taxonomies. Cultivars inherit the species' values and override what
differs.

```yaml
id: solanum-lycopersicum
scientific_name: Solanum lycopersicum
common_names: {en-US: [tomato]}
family: Solanaceae
life_cycle: annual          # as grown in most US gardens
season: warm                # warm | cool: when it's grown (decision 5)
light:
  min_hours: 6              # direct sun a day, while it grows
  ideal_hours: 8
  sources: [source-a, source-b]
frost:
  tolerance: none           # none | light | hard
  sources: [source-a]
days_to_maturity: {from_transplant: [50, 90]}
spacing_m: {in_row: [0.45, 0.9], between_rows: [0.9, 1.2]}
cultivars:
  - id: solanum-lycopersicum/cherokee-purple
    name: Cherokee Purple
    days_to_maturity: {from_transplant: [75, 85]}
    growth_habit: indeterminate
    sources: [...]
```

Step 1 records only these fields (decision 3). Water, germination
temperatures and the rest come with the features that use them.

### Relations, problems, remedies, regions

Unchanged from the proposal, for steps 2-5:

- **Relations**: companion and antagonist pairs with a mechanism and an
  **evidence level**: `trial` (peer-reviewed field trials), `extension`
  (recommended by a university extension service or USDA), `traditional`
  (common advice without a known study). Much companion planting is
  tradition; the app says so, or filters to `trial` and `extension`.
- **Problems**: pests, diseases and disorders, with their hosts, signs and
  the conditions that favor them (`favored_by`: temperature, leaf wetness),
  for forecast-based warnings later.
- **Remedies**: organic only, cultural and mechanical first, then
  biological and materials. "Organic" means allowed under the USDA National
  Organic Program (7 CFR Part 205: synthetics only from the National List,
  §205.601; non-synthetics unless prohibited, §205.602); products by active
  ingredient, not brand; the app always says to follow the label (EPA
  registration, or FIFRA 25(b) minimum-risk exemption). Each remedy records
  its pre-harvest interval where one applies (decision 7).
- **Regions**: hardiness zones and frost dates, from the USDA Plant
  Hardiness Zone Map and NOAA climate normals, shipped as a compact lookup
  the phone answers from offline by the site's geo-reference.

### Sources

```yaml
id: source-a
kind: extension             # trial | extension | government | book | website
title: ...
publisher: ...
url: ...
accessed: 2026-12-07
license_note: Facts only; text not copied.
```

## How facts get in (decision 4)

Every number comes from a source someone has actually read, not from
memory. For step 1:

- **University extension and USDA publications only**, preferring a few
  broad ones (a state's vegetable planting guide covers dozens of crops) so
  each fact has one or two citations, and noting where they disagree (as a
  range, or two values with their sources).
- **Written in our own words**; facts, not text (see licensing below).
- **Claude drafts, Jacob spot-checks**: each record is drafted from the
  fetched publications, with its citations; Jacob checks a handful of crops
  against their sources before the first release, and any record anyone
  doubts. Remedy entries (step 5) get a stricter review: someone with
  horticultural standing (an extension Master Gardener) before release.

## Licensing of sources

Facts aren't copyrightable, but text and compilations can be. Write in our
own words; cite, don't copy. US federal works (USDA, NOAA, EPA) are
generally public domain; extension publications are usually copyrighted
text: use the facts, cite the publication. Don't import a database wholesale
without checking its license: a share-alike source makes the dataset
share-alike, and a non-commercial one can't be used if VG is ever sold.

## Build and release (decision 2)

```mermaid
flowchart LR
  yaml[YAML records] --> validate[validate<br/>JSON Schema, links, sources]
  validate --> build[build]
  build --> json[(vg_data-2026.12.0.json)]
  json --> release[GitHub release<br/>+ checksum]
```

- **Validation** (Python, in CI): every record matches its schema; every
  reference (a relation's taxa, a remedy's problem, every source id)
  resolves; every claim has at least one source.
- **Build** writes **one JSON file**: a `meta` object (dataset version,
  schema version, build date, counts) and the records, cultivars resolved
  against their species. Hundreds of taxa make a file of a few hundred KB:
  no database needed to read it, and vg_core (yaml-cpp, already a
  dependency), Dart and Python read JSON with what they have.
- **Versions**: `YEAR.MONTH.PATCH` for the data; an integer **schema
  version** that readers check. New data in the same schema is safe to pick
  up; a new schema needs a reader that knows it.
- Apps download new releases and keep the last good one; the app ships with
  one. A garden's derived values record the dataset version they used.

## In vg_core

A small reader gives typed access; apps never parse the release themselves,
so the schema can change behind it:

```cpp
namespace vg::knowledge {
class Dataset {
 public:
  static Dataset open(const std::filesystem::path& json);  // Checks the schema version.
  std::optional<Taxon> taxon(std::string_view id) const;
  std::vector<Taxon> taxa() const;
  std::string version() const;
  // Later: relations, problems_of, remedies (cultural first).
};
}
```

With yaml-cpp it can live beside the settings code; the C API gets
`vg_knowledge_*` for the phone (the taxa list for choosing a planting, and
a taxon's needs).

## The light check (garden phase 3, decision 5)

A planting's light check: over the months it's in the ground, the place's
sun (its p50, and p10 for the shadier part) against the taxon's
`light.min_hours` and `ideal_hours`: **enough**, **enough for part of it**
(p50 over the minimum, p10 under), **short** (under the minimum), with the
months that fall short. Which months: the planting's own dates when it has
them (planted, expected harvest from days to maturity); before that, the
taxon's season against the garden's frost dates: **the user enters the last
spring and first fall frost dates** for the garden (from their extension
office or a frost-date lookup) until step 3's regions fill them in.

## 1b: the reader (2026-12-07)

`vg::knowledge::Dataset` (`vg_core/config/knowledge.hpp`, in
`vg_core_config` beside the settings, which already reads YAML and so JSON):
opens a release, refuses another dataset or schema version, gives the taxa
by id with each fact typed (ranges as low and high, NaN where no source
gives it), their sources, and a search by common or scientific name. C API
10, `vg_knowledge_*`: the taxa as flat records (enums for season, frost
class, the light figure's basis), a source by id. Tested on vg_data's own
step-1 release (37 taxa, every cited source found).

## Rollout

| # | Task | Done when |
| --- | --- | --- |
| 1 | **Repository, schema and about 30 vegetables and herbs**: README and license; schema and validation; the build and a first release; taxa with names, family, season, light, frost tolerance, days to maturity and spacing, each cited | A release with 30 taxa validates; Jacob's spot-check of a handful against their sources passes |
| 1b | **The reader in vg_core**: `vg::knowledge::Dataset`, C API `vg_knowledge_*` | vg_core reads the release; the phone lists taxa |
| - | **Garden phase 3**: plantings in a place (planned, planted), the light check, the garden's frost dates | "Tomatoes in Bed 1: enough" on the phone, from the yard's sun |
| 2 | **Relations**, with evidence levels | |
| 3 | **Regions**: frost dates and hardiness zones from the site's location | The frost dates filled in without asking |
| 4 | **Problems** for the same crops | |
| 5 | **Remedies**, reviewed | |

## Decisions for Jacob

1. **Keep the name `vg_data`** (recommended): the repository exists, and
   "data" leaves room for regions and problems. *Or*: `vg_plants`,
   `vg_knowledge` (a rename now costs little).
2. **Release as one JSON file, not SQLite** (recommended; changes the
   proposal): small enough, readable by vg_core with yaml-cpp (already a
   dependency), by Dart and Python as they are, and diffable between
   releases; matches the garden's no-SQLite decision. *Or*: SQLite as
   proposed (a new dependency in vg_core and the app).
3. **Step 1's fields: names, family, season, light, frost tolerance, days
   to maturity, spacing** (recommended): what the light check and a
   planting's dates need, plus spacing, which the same guides give. *Or*:
   the proposal's full set (water, germination temperatures) now.
4. **Extension and USDA sources only for step 1; Claude drafts from the
   fetched publications, Jacob spot-checks a handful** (recommended). *Or*:
   Jacob reviews every record.
5. **The light check over the planting's months; frost dates entered by the
   user until regions** (recommended). *Or*: a fixed growing season (May to
   September) for everything until regions.
6. **Vegetables and herbs first** (recommended): what the light check is
   for; flowers and fruit trees after the first release. *Or*: common
   flowers and fruit from the start.
7. **Pre-harvest intervals recorded with remedies from the start**
   (recommended, for step 5): a remedy safe on roses may not be allowed on
   food crops near harvest. *Or*: later.
8. **CC BY 4.0, public from the first release** (recommended): attribution
   only, so others can use and correct it; public invites corrections from
   gardeners and extension agents. *Or*: private until it's bigger.
