%% itu-aiaa.bst
%% AIAA-style numbered references for ITU UCK/UZB graduation project reports.
%% References are numbered in order of citation (like unsrt).
%% Format follows the examples in "Template for Graduation Project Reports (23.01.2022)":
%%   Vatistas, G. H., Lin, S., and Kwok, C. K., "Title," Journal, Vol. 24, No. 11, 1986, pp. 1872-1873.
%%       doi: 10.2514/3.13046

ENTRY
  { address author booktitle chapter doi edition editor howpublished
    institution journal key month note number organization pages
    publisher school series title type url version volume year }
  {}
  { label }

INTEGERS { output.state before.all mid.sentence after.quote }

FUNCTION {init.state.consts}
{ #0 'before.all :=
  #1 'mid.sentence :=
  #2 'after.quote :=
}

STRINGS { s t }

% Items are separated by ", ". After a quoted title the comma is already
% inside the quotes, so only a space is written.
FUNCTION {output.nonnull}
{ 's :=
  output.state mid.sentence =
    { ", " * write$ }
    { output.state after.quote =
        { " " * write$ }
        'write$
      if$
    }
  if$
  mid.sentence 'output.state :=
  s
}

FUNCTION {output}
{ duplicate$ empty$
    'pop$
    'output.nonnull
  if$
}

FUNCTION {output.check}
{ 't :=
  duplicate$ empty$
    { pop$ "empty " t * " in " * cite$ * warning$ }
    'output.nonnull
  if$
}

% Title in double quotes with the comma inside: ``Title,''
FUNCTION {output.quoted}
{ duplicate$ empty$
    { pop$ "empty title in " cite$ * warning$ }
    { "``" swap$ * ",''" * output.nonnull
      after.quote 'output.state :=
    }
  if$
}

FUNCTION {output.bibitem}
{ newline$
  "\bibitem{" write$
  cite$ write$
  "}" write$
  newline$
  ""
  before.all 'output.state :=
}

% End of entry: period, then the DOI on its own line (as in the template).
FUNCTION {fin.entry}
{ add.period$
  write$
  doi empty$
    'skip$
    { newline$ "\bibdoi{" doi * "}" * write$ }
  if$
  newline$
}

FUNCTION {not}
{   { #0 }
    { #1 }
  if$
}

FUNCTION {and}
{   'skip$
    { pop$ #0 }
  if$
}

FUNCTION {or}
{   { pop$ #1 }
    'skip$
  if$
}

FUNCTION {field.or.null}
{ duplicate$ empty$
    { pop$ "" }
    'skip$
  if$
}

FUNCTION {emphasize}
{ duplicate$ empty$
    { pop$ "" }
    { "\textit{" swap$ * "}" * }
  if$
}

INTEGERS { nameptr namesleft numnames }

% "Last, F. M., Jr." with ", and " before the last name (AIAA serial comma).
FUNCTION {format.names}
{ 's :=
  #1 'nameptr :=
  s num.names$ 'numnames :=
  numnames 'namesleft :=
    { namesleft #0 > }
    { s nameptr "{vv~}{ll}{, f.}{, jj}" format.name$ 't :=
      nameptr #1 >
        { namesleft #1 >
            { ", " * t * }
            { t "others" =
                { ", et~al." * }
                { ", and " * t * }
              if$
            }
          if$
        }
        't
      if$
      nameptr #1 + 'nameptr :=
      namesleft #1 - 'namesleft :=
    }
  while$
}

% "F. M. Last" form, used after "edited by".
FUNCTION {format.names.fl}
{ 's :=
  #1 'nameptr :=
  s num.names$ 'numnames :=
  numnames 'namesleft :=
    { namesleft #0 > }
    { s nameptr "{f.~}{vv~}{ll}{, jj}" format.name$ 't :=
      nameptr #1 >
        { namesleft #1 >
            { ", " * t * }
            { numnames #2 >
                { "," * }
                'skip$
              if$
              t "others" =
                { " et~al." * }
                { " and " * t * }
              if$
            }
          if$
        }
        't
      if$
      nameptr #1 + 'nameptr :=
      namesleft #1 - 'namesleft :=
    }
  while$
}

FUNCTION {format.authors}
{ author empty$
    { "" }
    { author format.names }
  if$
}

FUNCTION {format.editors.book}
{ editor empty$
    { "" }
    { editor format.names
      editor num.names$ #1 >
        { " (eds.)" * }
        { " (ed.)" * }
      if$
    }
  if$
}

FUNCTION {format.edited.by}
{ editor empty$
    { "" }
    { "edited by " editor format.names.fl * }
  if$
}

INTEGERS { multiresult }

FUNCTION {multi.page.check}
{ 't :=
  #0 'multiresult :=
    { multiresult not
      t empty$ not
      and
    }
    { t #1 #1 substring$
      duplicate$ "-" =
      swap$ duplicate$ "," =
      swap$ "+" =
      or or
        { #1 'multiresult := }
        { t #2 global.max$ substring$ 't := }
      if$
    }
  while$
  multiresult
}

FUNCTION {n.dashify}
{ 't :=
  ""
    { t empty$ not }
    { t #1 #1 substring$ "-" =
        { t #1 #2 substring$ "--" = not
            { "--" *
              t #2 global.max$ substring$ 't :=
            }
            {   { t #1 #1 substring$ "-" = }
                { "-" *
                  t #2 global.max$ substring$ 't :=
                }
              while$
            }
          if$
        }
        { t #1 #1 substring$ *
          t #2 global.max$ substring$ 't :=
        }
      if$
    }
  while$
}

FUNCTION {format.pages}
{ pages empty$
    { "" }
    { pages multi.page.check
        { "pp.~" pages n.dashify * }
        { "p.~" pages * }
      if$
    }
  if$
}

FUNCTION {format.vol}
{ volume empty$
    { "" }
    { "Vol.~" volume * }
  if$
}

FUNCTION {format.num}
{ number empty$
    { "" }
    { "No.~" number * }
  if$
}

FUNCTION {format.date}
{ year empty$
    { "" }
    { month empty$
        { year }
        { month " " * year * }
      if$
    }
  if$
}

FUNCTION {format.edition}
{ edition empty$
    { "" }
    { edition text.length$ #2 >
        { edition }
        { edition "1" =
            { "1st" }
            { edition "2" =
                { "2nd" }
                { edition "3" =
                    { "3rd" }
                    { edition "th" * }
                  if$
                }
              if$
            }
          if$
        }
      if$
      " ed." *
    }
  if$
}

FUNCTION {format.url}
{ url empty$
    { "" }
    { "URL: \url{" url * "}" * }
  if$
}

% ---------------------------------------------------------------- entry types

FUNCTION {article}
{ output.bibitem
  format.authors "author" output.check
  title output.quoted
  journal emphasize "journal" output.check
  format.vol output
  format.num output
  note output
  number empty$
    { format.date }
    { year field.or.null }
  if$
  "year" output.check
  format.pages output
  fin.entry
}

FUNCTION {book}
{ output.bibitem
  author empty$
    { format.editors.book "author and editor" output.check }
    { format.authors output.nonnull }
  if$
  title emphasize "title" output.check
  format.edition output
  series output
  publisher "publisher" output.check
  address output
  format.date "year" output.check
  chapter empty$
    'skip$
    { "Chap.~" chapter * output }
  if$
  format.pages output
  note output
  fin.entry
}

FUNCTION {incollection}
{ output.bibitem
  format.authors "author" output.check
  title output.quoted
  booktitle emphasize "booktitle" output.check
  format.edited.by output
  series output
  publisher output
  address output
  format.date "year" output.check
  format.pages output
  note output
  fin.entry
}

FUNCTION {inbook} { incollection }

FUNCTION {inproceedings}
{ output.bibitem
  format.authors "author" output.check
  title output.quoted
  booktitle emphasize "booktitle" output.check
  note output
  format.edited.by output
  format.vol output
  organization output
  publisher output
  address output
  format.date "year" output.check
  format.pages output
  fin.entry
}

FUNCTION {conference} { inproceedings }

FUNCTION {proceedings}
{ output.bibitem
  format.editors.book output
  title emphasize "title" output.check
  note output
  organization output
  publisher output
  address output
  format.date "year" output.check
  fin.entry
}

FUNCTION {techreport}
{ output.bibitem
  format.authors "author" output.check
  title output.quoted
  institution "institution" output.check
  type empty$
    { number empty$
        { "" }
        { "Rept.~" number * }
      if$
    }
    { number empty$
        { type }
        { type "~" * number * }
      if$
    }
  if$
  output
  address output
  format.date "year" output.check
  note output
  fin.entry
}

FUNCTION {phdthesis}
{ output.bibitem
  format.authors "author" output.check
  title output.quoted
  type empty$
    { "Ph.D. Dissertation" }
    { type }
  if$
  output
  school "school" output.check
  address output
  format.date "year" output.check
  fin.entry
}

FUNCTION {mastersthesis}
{ output.bibitem
  format.authors "author" output.check
  title output.quoted
  type empty$
    { "M.S. Thesis" }
    { type }
  if$
  output
  school "school" output.check
  address output
  format.date "year" output.check
  fin.entry
}

% Software, e.g. "MOSEK Optimization Toolbox for MATLAB, Software Package, Ver. 11.2, MOSEK ApS, Copenhagen, Denmark, 2025."
FUNCTION {software}
{ output.bibitem
  format.authors output
  title "title" output.check
  howpublished empty$
    { "Software Package" }
    { howpublished }
  if$
  output
  version empty$
    'skip$
    { "Ver.~" version * output }
  if$
  organization output
  publisher output
  address output
  format.date output
  fin.entry
}

FUNCTION {manual} { software }

FUNCTION {misc}
{ output.bibitem
  format.authors output
  title output.quoted
  howpublished output
  note output
  format.date output
  format.url output
  fin.entry
}

FUNCTION {online} { misc }

FUNCTION {booklet} { misc }

FUNCTION {unpublished}
{ output.bibitem
  format.authors "author" output.check
  title output.quoted
  note "note" output.check
  format.date output
  fin.entry
}

FUNCTION {default.type} { misc }

MACRO {jan} {"Jan."}
MACRO {feb} {"Feb."}
MACRO {mar} {"March"}
MACRO {apr} {"April"}
MACRO {may} {"May"}
MACRO {jun} {"June"}
MACRO {jul} {"July"}
MACRO {aug} {"Aug."}
MACRO {sep} {"Sept."}
MACRO {oct} {"Oct."}
MACRO {nov} {"Nov."}
MACRO {dec} {"Dec."}

READ

STRINGS { longest.label }

INTEGERS { number.label longest.label.width }

FUNCTION {initialize.longest.label}
{ "" 'longest.label :=
  #1 'number.label :=
  #0 'longest.label.width :=
}

FUNCTION {longest.label.pass}
{ number.label int.to.str$ 'label :=
  number.label #1 + 'number.label :=
  label width$ longest.label.width >
    { label 'longest.label :=
      label width$ 'longest.label.width :=
    }
    'skip$
  if$
}

EXECUTE {initialize.longest.label}

ITERATE {longest.label.pass}

FUNCTION {begin.bib}
{ preamble$ empty$
    'skip$
    { preamble$ write$ newline$ }
  if$
  "\begin{thebibliography}{"  longest.label  * "}" * write$ newline$
}

EXECUTE {begin.bib}

EXECUTE {init.state.consts}

ITERATE {call.type$}

FUNCTION {end.bib}
{ newline$
  "\end{thebibliography}" write$ newline$
}

EXECUTE {end.bib}
